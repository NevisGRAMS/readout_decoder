//
// Created by Jon Sensenig on 3/14/25.
//

#include "process_events.h"
#include "charge_light_decoder.h"
#include <algorithm>
#include <array>
#include <cerrno>


ProcessEvents::ProcessEvents(const uint16_t light_slot,
    bool use_charge_roi,
    const std::vector<uint16_t> &channel_threshold,
    bool skip_beam_roi):
    use_charge_roi_(use_charge_roi),
    channel_threshold_(channel_threshold),
    skip_beam_roi_(skip_beam_roi),
    charge_light_decoder_(nullptr), light_slot_(light_slot) {
    charge_light_decoder_ = std::make_unique<decoder::Decoder>();
    channel_full_waveform_.reserve(num_light_channels_);
    channel_full_axis_.reserve(num_light_channels_);
}

ProcessEvents::~ProcessEvents() {
    CloseFile();
    charge_light_decoder_.reset(nullptr);
}

void ProcessEvents::CloseFile() {
    word_idx_ = 0;
    event_number_ = 0;
    binary_32b_word_counter_ = 0;
    if (data_file_) {
        std::cout << "Closing data file!" << std::endl;
        open_file_name_ = "";
        file_buffer_.reset(nullptr);
        fclose(data_file_);
        data_file_ = nullptr;
    }
}

bool ProcessEvents::OpenFile(const std::string &file_name) {

    if (open_file_name_ == file_name) {
        std::cout << "File already opened!" << std::endl;
        return true;
    }
    CloseFile();

    std::cout << "Opening file " << file_name << std::endl;
    data_file_ = fopen(file_name.c_str(), "rb");
    if(data_file_ == nullptr) {
        std::cerr << "Could not open file: " << file_name << std::endl;
        return false;
    }

    // Get file size
    const long lCurPos = ftell(data_file_);
    fseek(data_file_, 0, 2);
    const long fileSize = ftell(data_file_);
    fseek(data_file_, lCurPos, 0);
    file_num_words_ = fileSize / sizeof(uint32_t);
    std::cout << "File size: " << fileSize << std::endl;

    // allocate space in the buffer for the whole file

    file_buffer_ = std::make_unique<uint32_t[]>(file_num_words_);
    std::cout << "Allocated file buffer.." << std::endl;

    fread(file_buffer_.get(), fileSize, 1, data_file_);
    if (ferror(data_file_)) {
        std::cerr << "Error reading file: " << file_name << std::endl;
        std::cerr << "Error code: [" << errno << "]" << std::endl;
        return false;
    }
    std::cout << "Read file.." << std::endl;
    open_file_name_ = file_name;
    return true;
}

void ProcessEvents::RestartFile() {
    // Restart at the beginning of the file.
    // Avoid reloading file but restart processing from beginning
    word_idx_ = 0;
    event_number_ = 0;
    binary_32b_word_counter_ = 0;
    // The next GetEvent() call will be the first of a fresh pass; disable
    // the gap check for it (otherwise it would compare against a stale
    // value from the previous pass).
    prev_q_event_number_ = -1;
}

std::vector<uint32_t> ProcessEvents::GetBinaryData(size_t num_words) {

    if (data_file_ == nullptr) { // Do nothing if file is not open
        return {};
    }
    // If requesting more than the remaining file data, only return the remaining words
    if ((binary_32b_word_counter_ + num_words) > file_num_words_) {
        num_words = file_num_words_ - binary_32b_word_counter_;
    }
    // Copy binary data into the vector upon its construction
    const uint32_t* start_ptr = &file_buffer_[binary_32b_word_counter_];
    const uint32_t* end_ptr   = start_ptr + num_words;
    std::vector<uint32_t> binary_data(start_ptr, end_ptr);

    binary_32b_word_counter_ = binary_32b_word_counter_ + num_words;

    return binary_data;
}


bool ProcessEvents::GetEvent() {

    bool read_charge_channel = false;
    bool read_light_channel = false;
    bool light_word_header_done = false;
    bool reading_light_channel_roi = false;
    size_t tmp_counter = 0;

    // Reset the per-event error bitword. From here on, any data-format
    // problem found while decoding this event will set a bit in
    // error_bitword_, which the caller can read via getErrorBitword()
    // after GetEvent() returns.
    clearErrorBitword();

    // Make sure the ADC vector is cleared and ready
    charge_light_decoder_->ResetAdcWordVector();

    // This will run from the start of the event until
    // end of event marker is reached or if all words are
    // read from file.

    while (word_idx_ < file_num_words_) {
        process_event_ = true;
        const uint32_t word_32 = file_buffer_[word_idx_];
        word_idx_++;
        if (decoder::Decoder::IsEventStart(word_32)) {
            // Reset the FEM header decoder state machine
            ClearFemVectors();
            continue;
        }
        if (decoder::Decoder::IsEventEnd(word_32)) {
            if ((event_number_ % 500) == 0) std::cout << "+++ Event [" << event_number_ << "]" << std::endl;
            // The last FEM in the event has no trailing FEM header to
            // trigger the check, so verify its ADC word count and
            // checksum here.
            CheckFemAdcCount();
            CheckFemChecksum();
            // Run all per-event data-format checks here, BEFORE FillFemDict()
            // moves the per-FEM vectors into event_struct_. Each check sets
            // its own bit(s) in error_bitword_ on failure.
            // Comment out an individual call below to skip that check
            // (e.g. for timing measurements).
            CheckExpectedFems();
            CheckTrigAndEventNumber();
            CheckFrameAndSampleNumber();
            CheckChannelCounts();
            CheckEventNumberGap();
            FillFemDict();
            event_number_++;
            return true;
        }
        if (use_event_stride_ && ((event_number_ % event_stride_) != 0)) {
            process_event_ = false;
        }

        if (decoder::Decoder::IsHeaderWord(word_32)) {
            // returns true when the last FEM header word is reached, so set the FEM data
            if (charge_light_decoder_->FemHeaderDecode(word_32)) {
                // We have just decoded the 6 headers for a new FEM. The
                // previous FEM's ADC data (if any) is now fully counted
                // in current_fem_adc_word_count_ / current_fem_checksum_;
                // verify both before SetFemData() pushes this new FEM's
                // expectations onto num_adc_word_v_ / check_sum_v_.
                CheckFemAdcCount();
                CheckFemChecksum();
                // Inspect the just-decoded headers (overflow/full flags
                // and header_pack tags) before SetFemData() moves on.
                CheckFemHeaders();
                SetFemData();
                current_fem_adc_word_count_ = 0;
                current_fem_checksum_       = 0;
                last_payload_word_          = 0;
            }
            continue;
        }

        const uint16_t slot_number = charge_light_decoder_->GetSlotNumber();
        for (size_t j = 0; j < 2; j++) {

            // FIXME The 16b words should be aligned as a 32b word at this point but should add check
            // 32b word & 0xFFFF is 1R the 1st word
            // (32b word >> 16) & 0xFFFF is 1L the 2nd word
            uint16_t word = j == 0 ? word_32 & 0xFFFF : (word_32 >> 16) & 0xFFFF;
            if (word == 0x0) continue;

            // Every non-zero 16-bit word reaching this point belongs to
            // the current FEM's ADC payload (channel start/end markers
            // 0x4xxx/0x5xxx/0xC000, ROI headers, ADC samples). Feed it
            // into both the FEMHeader2 word-count check and the
            // FEMHeader5 checksum check; remember the last word seen
            // for the L-FEM's "exclude closing 0xC000" rule below.
            current_fem_adc_word_count_++;
            current_fem_checksum_ += word;
            last_payload_word_ = word;

            if (decoder::Decoder::ChargeChannelStart(word) && !read_charge_channel && slot_number != light_slot_) {
                // std::cout << "ChargeChannel Start " << (word & 0x3F) << "\n";
                read_charge_channel = true;
            }
            else if (decoder::Decoder::ChargeChannelEnd(word) && read_charge_channel && slot_number != light_slot_) {
                read_charge_channel = false;
                if (process_event_) {
                    if (use_charge_roi_) {
                        ChargeRoi(charge_channel_number_++, charge_light_decoder_->GetAdcWords());
                    } else {
                        charge_adc_.push_back(charge_light_decoder_->GetAdcWords());
                        charge_channel_.push_back(charge_channel_number_++);
                   }
                }
                charge_light_decoder_->ResetAdcWordVector();
            }
            else if (read_charge_channel) {
                charge_light_decoder_->DecodeAdcWord(word);
                // charge_light_decoder_->GetChargeAdcChunk<595>(word_idx_, j, file_buffer_, &charge_adc_arr_);
                // j = 1; // we are guaranteed to have the chunk aligned to the 32b word so break the loop
                // break; // we are guaranteed to have the chunk aligned to the 32b word so break the loop
            }
            else if (decoder::Decoder::LightChannelStart(word) && slot_number == light_slot_) {
                read_light_channel = true;
                // Initialize everything just to make sure nothing persists from the previous
                // event. A fresh event should have a fresh start
                charge_light_decoder_->LightWord = 0;
                charge_light_decoder_->ResetAdcWordVector();
                light_word_header_done = false;
                reading_light_channel_roi = false;
            }
            else if (decoder::Decoder::LightChannelEnd(word) && slot_number == light_slot_) {
                read_light_channel = false;
            }
            // ROIs within a light FEM
            else if (read_light_channel) {
                // std::cout <<  std::hex << word << ",";
                if (!decoder::Decoder::LightChannelIntmed(word)) {
                    // std::cerr << "Unexpected word ID!" << std::endl;
                }
                if (decoder::Decoder::LightRoiHeader1(word) || !light_word_header_done) {
                    // We need to check first in case there was no ROI end marker in which case we
                    // need to reset the ROI header state machine and clear the sample array.
                    if (decoder::Decoder::LightRoiHeader1(word)) {
                        // If there was no end of ROI marker, drop data, reset and keep going
                        if (reading_light_channel_roi) {
                            charge_light_decoder_->LightWord = 0;
                            charge_light_decoder_->ResetAdcWordVector();
                        }
                        reading_light_channel_roi = true;
                    }
                    if (decoder::Decoder::LightValidRoiHeader(word)) light_word_header_done = charge_light_decoder_->FemLightDecode(word);
                    // Unexpected end ROI marker, reset everything
                    if (decoder::Decoder::LightRoiEnd(word)) {
                        charge_light_decoder_->LightWord = 0;
                        charge_light_decoder_->ResetAdcWordVector();
                        reading_light_channel_roi = false;
                        light_word_header_done = false;
                    }
                    // std::cout << " RH1" << std::dec << " [" << tmp_counter << "] ";
                }
                else if (decoder::Decoder::LightRoiEnd(word) && reading_light_channel_roi) {
                    // std::cout << " RE" << std::dec << " ["<< tmp_counter << "] ";
                    charge_light_decoder_->LightWord = 0;
                    uint16_t disc_id = charge_light_decoder_->GetLightTriggerId();
                    if(process_event_ && (!skip_beam_roi_ || (disc_id != 0x4)) && reading_light_channel_roi) {
                        light_adc_.push_back(charge_light_decoder_->GetAdcWords());
                        light_channel_.push_back(charge_light_decoder_->GetLightChannel());
                        light_trigger_id_.push_back(disc_id);
                        light_header_tag_.push_back(charge_light_decoder_->GetLightHeaderTag());
                        light_word_tag_.push_back(charge_light_decoder_->GetLightWordTag());
                        light_frame_number_.push_back(charge_light_decoder_->GetLightFrameNumber());
                        light_frame_mod8_.push_back(charge_light_decoder_->GetLightFrameMod8());
                        light_sample_number_.push_back(charge_light_decoder_->GetLightSampleNumber());
                    }
                    charge_light_decoder_->ResetAdcWordVector();
                    light_word_header_done = false;
                    reading_light_channel_roi = false;
                    tmp_counter = 0;
                }
                else if (reading_light_channel_roi && light_word_header_done) {
                    // ADC samples after the 3 ROI header words.
                    // Firmware usually tags them 0xAxxx (bits[13:12]==2 == LightRoiHeader2),
                    // but every 8th sample is tagged 0x8xxx (bits[13:12]==0). Both carry a
                    // valid 12-bit ADC in the low bits; requiring only LightRoiHeader2 drops
                    // exactly 32 samples from a 256-sample ROI (→ 224). Match DQM/Python:
                    // accept any non-header1 / non-end intermediate word as ADC.
                    tmp_counter++;
                    charge_light_decoder_->DecodeAdcWord(word);
                }
                else {
                    // std::cout << "Unexpected light word! " << (word & 0x3000)  << " "
                    // << light_word_header_done << std::endl;
                }
            }
        }
    }

    if (data_file_ != nullptr) {
        fclose(data_file_);
        data_file_ = nullptr;
    }

    std::cout << "event_number_: " << event_number_ << std::endl;
    return false;
}

void ProcessEvents::ChargeRoi(const uint16_t channel, const std::vector<uint16_t> &charge_words) {
    const size_t pre_samples = 10;
    const size_t num_samples = 40;
    const uint16_t thresh = channel_threshold_.at(channel);
    bool is_roi_window = false;
    size_t end_idx = 0;

    std::vector<uint16_t> tmp_charge_words;
    std::vector<uint16_t> tmp_charge_idx;

    // Construct a channel empty vector and note which channel it is
    // charge_channel_.push_back(channel);
    // charge_adc_.emplace_back();
    // charge_adc_idx_.emplace_back();

    // The idea is to find when a channel crosses a threshold based on each channel's measured
    // baseline and RMS. When the channel goes above threshold M samples before the crossing
    // are saved and when it goes below threshold N samples are saved after. The absolute index
    // is also saved so the full waveform can be reconstructed from ROIs.
    for (size_t sample = 0; sample < charge_words.size(); sample++) {
        if (charge_words.at(sample) > thresh && !is_roi_window) {
            // Make sure we don't run off the front of the vector and don't repeat samples that
            // are from a close pulses.
            size_t start_idx = (sample < pre_samples) ? 0 : sample - pre_samples;
            start_idx -= (sample < end_idx + pre_samples + 1) && (sample > pre_samples-1) ? (sample - end_idx) : 0;
            for (size_t pre = start_idx; pre < sample+1; pre++) {
                tmp_charge_words.push_back(charge_words.at(pre));
                tmp_charge_idx.push_back(pre);
            }
            is_roi_window = true;
            end_idx = sample;
        } else {
            if (is_roi_window && (sample < end_idx+num_samples)) {
                tmp_charge_words.push_back(charge_words.at(sample));
                tmp_charge_idx.push_back(sample);
                if (sample == (end_idx+num_samples-1)) {
                    charge_adc_.emplace_back(tmp_charge_words);
                    charge_adc_idx_.emplace_back(tmp_charge_idx);
                    charge_channel_.push_back(channel);
                    tmp_charge_words.clear();
                    tmp_charge_idx.clear();
                    is_roi_window = false;
                    end_idx = sample;
                }
            } else {
                // continue;
                end_idx = sample;
            }
        }
    }
    // In case there is a partial ROI
    if (!tmp_charge_words.empty()) {
        charge_adc_.emplace_back(tmp_charge_words);
        charge_adc_idx_.emplace_back(tmp_charge_idx);
        charge_channel_.push_back(channel);
    }
}

// Check that the event contains exactly the set of FEM slots configured
// via SetExpectedSlots(). Sets:
//   - missing_fem  if any expected slot does not appear exactly once
//                  (absent OR duplicated).
//   - wrong_slot   if any decoded slot is not in the expected set.
// Skipped (both sub-checks) when no expected slots have been configured.
void ProcessEvents::CheckExpectedFems() {
    if (expected_slots_.empty()) return;

    // Count occurrences of each decoded slot. Slot numbers are 5 bits in
    // hardware (FEMHeader1.slot_number), so a fixed-size 32-entry table is
    // both sufficient and faster than std::map for this hot path.
    std::array<uint8_t, 32> slot_count{};
    for (const uint16_t slot : slot_number_v_) {
        if (slot < slot_count.size()) {
            slot_count[slot]++;
        } else {
            // Slot number out of representable range -> definitely wrong.
            SetErrorBit(EventErrorBit::wrong_slot);
        }
    }

    for (const uint16_t slot : expected_slots_) {
        if (slot >= slot_count.size() || slot_count[slot] != 1) {
            SetErrorBit(EventErrorBit::missing_fem);
            break;
        }
    }

    // Any decoded slot not in the expected set is a wrong_slot error.
    for (size_t slot = 0; slot < slot_count.size(); ++slot) {
        if (slot_count[slot] == 0) continue;
        const bool expected = std::find(expected_slots_.begin(),
                                        expected_slots_.end(),
                                        static_cast<uint16_t>(slot))
                              != expected_slots_.end();
        if (!expected) {
            SetErrorBit(EventErrorBit::wrong_slot);
            break;
        }
    }
}

// Walk the per-FEM vectors in parallel and pull out:
//   - q_value_out / have_q_out  : the value reported by the Q-FEMs (after
//                                 applying `transform`), and whether
//                                 any Q-FEM was seen at all.
//   - l_value_out / have_l_out  : the value reported by the L-FEM, and
//                                 whether it was seen.
//   - q_mismatch_out            : true if two or more Q-FEMs reported
//                                 different values (after transform).
// `transform` is applied to each raw value before comparison (used to
// strip the reconstructed upper bits of trig_frame#, for example).
//
// Private helper -- avoids copy-pasting the same loop across the four
// per-field header checks below.
template <typename T, typename F>
static void find_q_and_l(const std::vector<uint16_t> &slots,
                         const std::vector<T> &values,
                         uint16_t light_slot,
                         F transform,
                         T &q_value_out, bool &have_q_out,
                         T &l_value_out, bool &have_l_out,
                         bool &q_mismatch_out)
{
    have_q_out = false;
    have_l_out = false;
    q_mismatch_out = false;
    for (size_t i = 0; i < slots.size(); ++i) {
        const T tv = transform(values[i]);
        if (slots[i] == light_slot) {
            l_value_out = tv;
            have_l_out = true;
        } else {
            if (have_q_out && tv != q_value_out) q_mismatch_out = true;
            q_value_out = tv;
            have_q_out = true;
        }
    }
}

// Check event_number (FEMHeader3) and trig_frame# (FEMHeader6 low 4b):
// Q-FEMs must all agree, and the L-FEM must additionally satisfy the
// configured offset / equality (unless compare_q_fems_only_ is set, in
// which case the L-FEM is excluded). Each field sets its own bit on
// failure (event_number_mismatch / trig_frame_mismatch).
void ProcessEvents::CheckTrigAndEventNumber() {
    if (slot_number_v_.size() < 2) return;
    const auto identity = [](uint32_t v) { return v; };

    // --- event_number (FEMHeader3) ---
    {
        uint32_t q_val = 0, l_val = 0;
        bool have_q = false, have_l = false, q_mismatch = false;
        find_q_and_l(slot_number_v_, event_number_v_, light_slot_,
                     identity, q_val, have_q, l_val, have_l, q_mismatch);
        if (q_mismatch) {
            SetErrorBit(EventErrorBit::event_number_mismatch);
        }
        if (have_q && have_l && !compare_q_fems_only_) {
            const int64_t expected = static_cast<int64_t>(q_val)
                                     + light_event_number_offset_;
            if (static_cast<int64_t>(l_val) != expected) {
                SetErrorBit(EventErrorBit::event_number_mismatch);
            }
        }
    }

    // --- trig_frame# (FEMHeader6, low 4 bits) ---
    // Hardware stores only the low 4 bits in FEMHeader6; the upper bits
    // of our reconstructed value come from event_frame#, which legitimately
    // differs between L and Q. So compare only the low 4 bits. No offset
    // applies -- all FEMs latch the same physical trigger, so the low 4
    // bits should match. Disagreement is expected in two cases:
    //   (1) boundary jitter: trigger lands near a 16-frame boundary and
    //       L vs Q happen to fall on opposite sides;
    //   (2) the L-FEM "stuck-event" anomaly (low 4 bits then stale).
    {
        const auto low4 = [](uint32_t v) -> uint32_t { return v & 0xF; };
        uint32_t q_val = 0, l_val = 0;
        bool have_q = false, have_l = false, q_mismatch = false;
        find_q_and_l(slot_number_v_, trigger_frame_number_v_, light_slot_,
                     low4, q_val, have_q, l_val, have_l, q_mismatch);
        if (q_mismatch) {
            SetErrorBit(EventErrorBit::trig_frame_mismatch);
        }
        if (have_q && have_l && !compare_q_fems_only_) {
            if (l_val != q_val) {
                SetErrorBit(EventErrorBit::trig_frame_mismatch);
            }
        }
    }
}

// Check event_frame# (FEMHeader4) and trig_sample# (FEMHeader6).
// event_frame# uses a strict L-vs-Q offset range; trig_sample# uses a
// circular-distance tolerance to absorb the frame-boundary case where
// one FEM crosses into the next frame and the other does not. Each
// field sets its own bit on failure (event_frame_mismatch /
// trig_sample_mismatch).
void ProcessEvents::CheckFrameAndSampleNumber() {
    if (slot_number_v_.size() < 2) return;
    const auto identity = [](uint32_t v) { return v; };

    // --- event_frame# (FEMHeader4) ---
    // Q-FEMs must agree exactly. The L-FEM is allowed within the
    // configured range [light_event_frame_offset_min_,
    // light_event_frame_offset_max_]; SetLightEventFrameOffsetRange()
    // widens it to cover the full Q-FEM readout window when needed.
    // Deviations outside the range flag a real anomaly such as the
    // L-FEM "stuck-event" lag (the L value carries over from a previous
    // event, drifting hundreds of frames from Q).
    {
        uint32_t q_val = 0, l_val = 0;
        bool have_q = false, have_l = false, q_mismatch = false;
        find_q_and_l(slot_number_v_, event_frame_number_v_, light_slot_,
                     identity, q_val, have_q, l_val, have_l, q_mismatch);
        if (q_mismatch) {
            SetErrorBit(EventErrorBit::event_frame_mismatch);
        }
        if (have_q && have_l && !compare_q_fems_only_) {
            const int64_t diff = static_cast<int64_t>(l_val)
                                 - static_cast<int64_t>(q_val);
            if (diff < light_event_frame_offset_min_ ||
                diff > light_event_frame_offset_max_) {
                SetErrorBit(EventErrorBit::event_frame_mismatch);
            }
        }
    }

    // --- trig_sample# (FEMHeader6) ---
    // Compare across FEMs using the CIRCULAR distance on the
    // [0, samples_per_frame) ring:
    //     raw_diff      = |L_sample - Q_sample|
    //     circular_diff = min(raw_diff, samples_per_frame - raw_diff)
    //     flag if circular_diff > trig_sample_tolerance_
    // The circular distance treats e.g. sample=255 and sample=0 as 1
    // sample apart, removing the false positive that strict arithmetic
    // would produce when one FEM crosses into the next frame and the
    // other does not. Independent of trig_frame# (bit 5).
    // Skipped when samples_per_frame_ == 0.
    if (samples_per_frame_ > 0) {
        const auto circ_diff = [this](uint32_t a, uint32_t b) {
            const uint32_t raw = (a > b) ? (a - b) : (b - a);
            const uint32_t wrap = samples_per_frame_ - raw;
            return raw < wrap ? raw : wrap;
        };
        uint32_t q_val = 0, l_val = 0;
        bool have_q = false, have_l = false, q_mismatch = false;
        for (size_t i = 0; i < slot_number_v_.size(); ++i) {
            const uint32_t v = trigger_sample_v_[i];
            if (slot_number_v_[i] == light_slot_) {
                l_val = v;
                have_l = true;
            } else {
                if (have_q && circ_diff(v, q_val) > trig_sample_tolerance_) {
                    q_mismatch = true;
                }
                q_val = v;
                have_q = true;
            }
        }
        if (q_mismatch) {
            SetErrorBit(EventErrorBit::trig_sample_mismatch);
        }
        if (have_q && have_l && !compare_q_fems_only_) {
            if (circ_diff(l_val, q_val) > trig_sample_tolerance_) {
                SetErrorBit(EventErrorBit::trig_sample_mismatch);
            }
        }
    }
}

// Check the number of charge channels seen against the expected per-FEM
// count, and verify that any L-FEM channel IDs are within the configured
// valid range. Skipped fields (expected count == 0) are no-ops, allowing
// individual sub-checks to be disabled from the caller.
void ProcessEvents::CheckChannelCounts() {
    // Q-FEM charge channel count. Channels are decoded in groups of 64
    // per Q-FEM (one per ChargeChannelEnd marker), so the expected total
    // is num_q_fems * expected_charge_channels_per_fem_.
    if (expected_charge_channels_per_fem_ > 0) {
        size_t num_q_fems = 0;
        for (const uint16_t slot : slot_number_v_) {
            if (slot != light_slot_) num_q_fems++;
        }
        const size_t expected = num_q_fems * expected_charge_channels_per_fem_;
        if (charge_channel_.size() != expected) {
            SetErrorBit(EventErrorBit::missing_channels);
        }
    }

    // L-FEM channel-ID range. We do NOT require any specific number of
    // ROIs (the L-FEM is in ROI mode, so the count varies per event),
    // but every channel ID that appears must be < max_light_channel_.
    if (max_light_channel_ > 0) {
        for (const uint16_t ch : light_channel_) {
            if (ch >= max_light_channel_) {
                SetErrorBit(EventErrorBit::missing_channels);
                break;
            }
        }
    }
}

// Cross-event check: the FEM-reported event_number must increase by
// exactly 1 between consecutive events. A larger gap means the firmware
// dropped one or more events before they reached the readout, which is
// invisible to all the per-event checks above. Note that GetEvent()
// returns every event regardless of use_event_stride_ (that flag only
// suppresses payload processing within an event), so the expected step
// is always +1.
//
// Implementation notes:
//   - The previous event_number is stored in prev_q_event_number_ (-1
//     before the first event of a pass / after RestartFile()).
//   - We always sample a Q-FEM (not the L-FEM), because the L-FEM has a
//     configured offset relative to the Q-FEMs which would muddy the
//     comparison.
//   - If no Q-FEM is present this event we leave prev_q_event_number_
//     unchanged, so the next event will compare against the last
//     known-good value rather than producing a spurious second gap.
void ProcessEvents::CheckEventNumberGap() {
    if (slot_number_v_.empty()) return;

    int64_t q_val = 0;
    bool have_q = false;
    for (size_t i = 0; i < slot_number_v_.size(); ++i) {
        if (slot_number_v_[i] != light_slot_) {
            q_val = static_cast<int64_t>(event_number_v_[i]);
            have_q = true;
            break;
        }
    }
    if (!have_q) return;

    if (prev_q_event_number_ >= 0 && q_val != prev_q_event_number_ + 1) {
        SetErrorBit(EventErrorBit::event_number_gap);
    }
    prev_q_event_number_ = q_val;
}

// Per-FEM inspection of the 6 headers that were just decoded into
// charge_light_decoder_->fem_header{1..6}_t. Runs immediately after
// FemHeaderDecode() returns true, so it sees the CURRENT (just-decoded)
// FEM's headers -- not any cross-FEM state. Sets:
//   - fem_status_warning  if FEMHeader1.overflow or FEMHeader1.full is
//                         asserted (FEM-reported buffer anomaly: data
//                         may be lost or about to be lost).
//   - bad_header_tag      if any of the 11 "header_pack_*" 4-bit fields
//                         that pad each header word is not 0xF. Those
//                         high nibbles are the same 0xF tag used by
//                         IsHeaderWord() to detect header words in the
//                         stream, so deviation almost always means we
//                         lost sync inside the 6-word header block.
//                         (Note: the leading 0xF on each header word is
//                         what made IsHeaderWord() fire in the first
//                         place, so this check is essentially a sanity
//                         check that the remaining 10 tags also match.)
void ProcessEvents::CheckFemHeaders() {
    const auto &h1 = charge_light_decoder_->fem_header1_t;
    const auto &h2 = charge_light_decoder_->fem_header2_t;
    const auto &h3 = charge_light_decoder_->fem_header3_t;
    const auto &h4 = charge_light_decoder_->fem_header4_t;
    const auto &h5 = charge_light_decoder_->fem_header5_t;
    const auto &h6 = charge_light_decoder_->fem_header6_t;

    if (h1.overflow || h1.full) {
        SetErrorBit(EventErrorBit::fem_status_warning);
    }

    if (h1.header_start_1 != 0xF ||
        h2.header_pack_0  != 0xF || h2.header_pack_1 != 0xF ||
        h3.header_pack_2  != 0xF || h3.header_pack_3 != 0xF ||
        h4.header_pack_4  != 0xF || h4.header_pack_5 != 0xF ||
        h5.header_pack_6  != 0xF || h5.header_pack_7 != 0xF ||
        h6.header_pack_8  != 0xF || h6.header_pack_9 != 0xF) {
        SetErrorBit(EventErrorBit::bad_header_tag);
    }
}

// Verify the FEM that just finished: compare current_fem_adc_word_count_
// (incremented per 16-bit ADC word in the GetEvent() loop) against the
// last entry of num_adc_word_v_ (= the FEMHeader2 expectation of the FEM
// whose payload just ended). Called both when a new FEM's headers
// complete AND at event_end, so every FEM in the event is verified
// exactly once.
//
// Skips when num_adc_word_v_ is empty (called before any FEM has been
// seen -- nothing to check yet).
void ProcessEvents::CheckFemAdcCount() {
    if (num_adc_word_v_.empty()) return;
    // FEMHeader2 encodes "length minus one": empirically, across every
    // clean event in pGRAMS_bin_441_0.dat, the actual 16-bit ADC word
    // count for both Q-FEM and L-FEM is exactly num_adc_words + 1
    // (equivalently, the very first channel-start marker 0x4000 of the
    // FEM ADC stream is not included in the header field). Add the +1
    // back here so the comparison is meaningful.
    const uint32_t expected = num_adc_word_v_.back() + 1;
    if (current_fem_adc_word_count_ != expected) {
        SetErrorBit(EventErrorBit::adc_count_mismatch);
    }
}

// Verify the FEM that just finished: compare the running checksum
// against FEMHeader5.checksum (pushed into check_sum_v_ on decode).
// Same call sites as CheckFemAdcCount; skips if no FEM has finished.
//
// Q-FEM and L-FEM differ on whether the closing channel-end marker is
// included in the firmware checksum (observed empirically):
//   - Q-FEM: INCLUDES the closing 0x503F -> compare full accumulator.
//   - L-FEM: EXCLUDES the closing 0xC000 -> subtract last_payload_word_.
// FEMHeader5 only stores 24 bits, so the 32-bit accumulator's natural
// overflow is harmless as long as we mask to the low 24 bits.
void ProcessEvents::CheckFemChecksum() {
    if (check_sum_v_.empty()) return;
    const bool is_light = (slot_number_v_.back() == light_slot_);
    const uint32_t sum = is_light
                           ? (current_fem_checksum_ - last_payload_word_)
                           : current_fem_checksum_;
    if ((sum & 0xFFFFFFu) != (check_sum_v_.back() & 0xFFFFFFu)) {
        SetErrorBit(EventErrorBit::checksum_mismatch);
    }
}

void ProcessEvents::SetFemData() {
    slot_number_v_.push_back(charge_light_decoder_->GetSlotNumber());
    event_number_v_.push_back(charge_light_decoder_->GetEventNumber());
    num_adc_word_v_.push_back(charge_light_decoder_->GetNumAdcWords());
    event_frame_number_v_.push_back(charge_light_decoder_->GetEventFrameNumber());
    trigger_frame_number_v_.push_back(charge_light_decoder_->GetTriggerFrameNumber());
    check_sum_v_.push_back(charge_light_decoder_->GetCheckSum());
    trigger_sample_v_.push_back(charge_light_decoder_->GetTriggerSample());
}

void ProcessEvents::ClearFemVectors() {
    charge_light_decoder_->HeaderWord = 0;
    charge_channel_number_ = 0;
    current_fem_adc_word_count_ = 0;
    current_fem_checksum_       = 0;
    last_payload_word_          = 0;
    charge_channel_.clear();
    charge_adc_.clear();
    charge_adc_idx_.clear();
    light_channel_.clear();
    light_trigger_id_.clear();
    light_header_tag_.clear();
    light_word_tag_.clear();
    light_adc_.clear();
    light_frame_number_.clear();
    light_frame_mod8_.clear();
    light_sample_number_.clear();
    event_number_v_.clear();
    slot_number_v_.clear();
    num_adc_word_v_.clear();
    event_frame_number_v_.clear();
    trigger_frame_number_v_.clear();
    check_sum_v_.clear();
    trigger_sample_v_.clear();
}

bool ProcessEvents::GetNumEvents(const size_t num_events) {
    size_t event_count = 0;
    while (GetEvent() && num_events > event_count) {
        event_count++;
    }

    if (data_file_ != nullptr) {
        fclose(data_file_);
        data_file_ = nullptr;
    }
    return true;
}

void ProcessEvents::FillFemDict() {

    // Clear and then init the vectors
    channel_full_waveform_.clear();
    channel_full_axis_.clear();
    for (size_t i = 0; i < num_light_channels_; i++) {
        channel_full_waveform_.emplace_back();
        channel_full_axis_.emplace_back();
    }
    // All ROIs should have the same number of samples but the hardware can fail
    // and cause samples to be dropped. Since numpy cannot handle ragged arrays
    // we set all the ROIs to the same length filling the missing samples with
    // 2^16 values which is obviously not an actual ADC value
    size_t max_size = 0;
    for (const auto & roi : light_adc_) { // for each ROI
        max_size = std::max(max_size, roi.size()); // num ROI samples
    }

    for (auto & roi : light_adc_) { // for each ROI
        roi.resize(max_size, UINT16_MAX); // ensure they are all the same length
    }

#ifdef USE_PYBIND11
    pybind11::dict fem_dict_;
    // FEM header
    fem_dict_["event_index"] = event_number_;
    fem_dict_["slot_number"] = vector_to_numpy_array_1d(slot_number_v_);
    fem_dict_["num_adc_word"] = vector_to_numpy_array_1d(num_adc_word_v_);
    fem_dict_["event_number"] = vector_to_numpy_array_1d(event_number_v_);
    fem_dict_["event_frame_number"] = vector_to_numpy_array_1d(event_frame_number_v_);
    fem_dict_["trigger_frame_number"] = vector_to_numpy_array_1d(trigger_frame_number_v_);
    fem_dict_["check_sum"] = vector_to_numpy_array_1d(check_sum_v_);
    fem_dict_["trigger_sample"] = vector_to_numpy_array_1d(trigger_sample_v_);
    // Light
    fem_dict_["light_channel"] = vector_to_numpy_array_1d(light_channel_);
    fem_dict_["light_trigger_id"] = vector_to_numpy_array_1d(light_trigger_id_);
    fem_dict_["light_header_tag"] = vector_to_numpy_array_1d(light_header_tag_);
    fem_dict_["light_word_tag"] = vector_to_numpy_array_1d(light_word_tag_);
    fem_dict_["light_frame_number"] = vector_to_numpy_array_1d(light_frame_number_);
    fem_dict_["light_readout_sample"] = vector_to_numpy_array_1d(light_sample_number_);
    fem_dict_["light_adc_words"] = vector_to_numpy_array_2d(light_adc_);
    // Charge
    fem_dict_["charge_channel"] = vector_to_numpy_array_1d(charge_channel_);
    fem_dict_["charge_adc_words"] = vector_to_numpy_array_2d(charge_adc_);
    fem_dict_["charge_adc_idx"] = vector_to_numpy_array_2d(charge_adc_idx_);

    event_dict_ = fem_dict_;

#else

    event_struct_.clear_event();
    event_struct_.slot_number = std::move(slot_number_v_);
    event_struct_.num_adc_word = std::move(num_adc_word_v_);
    event_struct_.event_number = std::move(event_number_v_);
    event_struct_.event_frame_number = std::move(event_frame_number_v_);
    event_struct_.trigger_frame_number = std::move(trigger_frame_number_v_);
    event_struct_.check_sum = std::move(check_sum_v_);
    event_struct_.trigger_sample = std::move(trigger_sample_v_);
    event_struct_.light_channel = std::move(light_channel_);
    event_struct_.light_trigger_id = std::move(light_trigger_id_);
    event_struct_.light_header_tag = std::move(light_header_tag_);
    event_struct_.light_word_tag = std::move(light_word_tag_);
    event_struct_.light_frame_number = std::move(light_frame_number_);
    event_struct_.light_frame_mod8 = std::move(light_frame_mod8_);
    event_struct_.light_sample_number = std::move(light_sample_number_);
    event_struct_.light_adc = std::move(light_adc_);
    event_struct_.charge_channel = std::move(charge_channel_);
    event_struct_.charge_adc = std::move(charge_adc_);
    event_struct_.charge_adc_idx = std::move(charge_adc_idx_);

#endif
}

// py::array_t<double> ReconstructLightAxis() {
//     constexpr int samples_per_frame = 255 * 32; // timesize * 32MHz
//     constexpr double light_sample_interval = 15.625;
//
//     const auto min_it = std::min_element(light_frame_number_.begin(), light_frame_number_.end());
//     uint32_t min_frame_number = min_it != light_frame_number_.end() ? *min_it : 0;
//
//     const double frame_offset = (charge_light_decoder_->GetTriggerFrameNumber() - min_frame_number) * light_sample_interval;
//     const double trigger_index = frame_offset + (charge_light_decoder_->GetTriggerSample() * 32);
//
//     std::array<double, 10 * samples_per_frame> light_axis{};
//     double tick_idx = 0;
//     for (auto &tick : light_axis) {
//         tick = (tick_idx - trigger_index) * light_sample_interval;
//         tick_idx++;
//     }
//     return py::array_t(light_axis.size(), &light_axis[0]);
// }

// void ProcessEvents::ReconstructLightWaveforms() {
//     constexpr size_t samples_per_frame = 255 * 32; // timesize * 32MHz
//
//     const auto min_it = std::min_element(light_frame_number_.begin(), light_frame_number_.end());
//     uint32_t min_frame_number = min_it != light_frame_number_.end() ? *min_it : 0;
//
//     for (size_t roi = 0; roi < light_channel_.size(); roi++) {
//         size_t channel = light_channel_.at(roi);
//         if (channel > 31) continue;
//         size_t frame_offset = (light_frame_number_.at(roi) - min_frame_number) * samples_per_frame;
//         size_t start_idx = light_sample_number_.at(roi) + frame_offset;
//         size_t end_idx = std::min((start_idx + light_adc_.at(roi).size()), samples_per_frame*8);
//         for (size_t idx = start_idx; idx < end_idx; idx++) {
//             // channel_full_waveform.at(channel).at(idx) = light_adc_.at(roi).at(idx - start_idx);
//             channel_full_waveform_[channel].push_back(light_adc_.at(roi).at(idx - start_idx));
//             channel_full_axis_[channel].push_back(idx);
//         }
//     }
// }

