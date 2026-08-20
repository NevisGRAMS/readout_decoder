//
// Created by Jon Sensenig on 3/14/25.
//

#include "process_events.h"
#include "charge_light_decoder.h"
#include <algorithm>
#include <array>
#include <cerrno>
#include <sys/mman.h>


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
    prev_event_number_by_slot_.fill(-1);
}

ProcessEvents::~ProcessEvents() {
    CloseFile();
    charge_light_decoder_.reset(nullptr);
}

void ProcessEvents::UnmapFileBuffer() {
    if (file_buffer_ != nullptr && file_map_bytes_ > 0) {
        munmap(file_buffer_, file_map_bytes_);
    }
    file_buffer_ = nullptr;
    file_map_bytes_ = 0;
}

void ProcessEvents::CloseFile() {
    word_idx_ = 0;
    event_number_ = 0;
    binary_32b_word_counter_ = 0;
    UnmapFileBuffer();
    if (data_file_) {
        std::cout << "Closing data file!" << std::endl;
        fclose(data_file_);
        data_file_ = nullptr;
    }
    open_file_name_ = "";
    prev_event_number_by_slot_.fill(-1);
    lag_hist_.clear();
    light_lag_ = -1;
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
    file_num_words_ = static_cast<size_t>(fileSize) / sizeof(uint32_t);
    std::cout << "File size: " << fileSize << std::endl;

    // Demand-page the file. GetEvent/SkipOneEvent only fault pages they
    // walk, so LBW n_event does not pull the unread tail into RAM.
    file_map_bytes_ = static_cast<size_t>(fileSize);
    if (file_map_bytes_ == 0) {
        file_buffer_ = nullptr;
    } else {
        void *mapped = mmap(nullptr, file_map_bytes_, PROT_READ, MAP_PRIVATE,
                            fileno(data_file_), 0);
        if (mapped == MAP_FAILED) {
            std::cerr << "mmap failed for " << file_name
                      << " errno=[" << errno << "]" << std::endl;
            fclose(data_file_);
            data_file_ = nullptr;
            file_map_bytes_ = 0;
            return false;
        }
        file_buffer_ = static_cast<uint32_t *>(mapped);
    }
    std::cout << "Mapped file.." << std::endl;
    open_file_name_ = file_name;
    return true;
}

void ProcessEvents::RestartFile() {
    // Restart at the beginning of the file.
    // Avoid reloading file but restart processing from beginning
    word_idx_ = 0;
    event_number_ = 0;
    binary_32b_word_counter_ = 0;
    prev_event_number_by_slot_.fill(-1);
    lag_hist_.clear();
    light_lag_ = -1;
}

std::vector<uint32_t> ProcessEvents::GetBinaryData(size_t num_words) {

    if (file_buffer_ == nullptr) {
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

    if (file_buffer_ == nullptr) {
        return false;
    }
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

    if (use_event_stride_ && event_stride_ > 1) {
        while ((event_number_ % event_stride_) != 0) {
            if (!SkipOneEvent()) {
                return false;
            }
        }
    }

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
            // Payload-dependent checks are invalid when ADC/ROI were skipped.
            if (charge_light_decoder_->HeaderWord != 0) {
                SetErrorBit(EventErrorBit::missing_fem);
            }
            if (decode_payload_) {
                CheckFemAdcCount();
                CheckFemChecksum();
            }
            CheckExpectedFems();
            CheckHeaderCounters();
            if (decode_payload_) {
                CheckChannelCounts();
                CheckUntypicalAdcCounts();
                CheckLightRoiInconsistent();
                CheckStuckChargeChannels();
            }
            CheckEventNumberGap();
            lag_hist_.push_back(SnapshotLagStamp());
            CheckLaggedLightCounters();
            FillFemDict();
            event_number_++;
            return true;
        }

        if (decoder::Decoder::IsHeaderWord(word_32)) {
            // returns true when the last FEM header word is reached, so set the FEM data
            if (charge_light_decoder_->FemHeaderDecode(word_32)) {
                if (decode_payload_) {
                    CheckFemAdcCount();
                    CheckFemChecksum();
                }
                CheckFemHeaders();
                SetFemData();
                current_fem_adc_word_count_ = 0;
                current_fem_checksum_       = 0;
                last_payload_word_          = 0;
            }
            continue;
        }

        if (!decode_payload_) {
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
            // ROIs within a light FEM.
            // Layout (pGRAMS_Data_Readout_Format.pdf §2.b):
            //   H1 0x9xxx, H2/H3 0xAxxx, then ADC 0xAxxx (some 0x8xxx),
            //   last ADC 0xBxxx. H2/H3 share tag bits with ADC, so they are
            //   skipped by position. Do not treat words before H1 as headers.
            else if (read_light_channel) {
                auto push_light_roi = [&]() {
                    const uint16_t disc_id = charge_light_decoder_->GetLightTriggerId();
                    if (process_event_ && (!skip_beam_roi_ || (disc_id != 0x4))) {
                        light_adc_.push_back(charge_light_decoder_->GetAdcWords());
                        light_channel_.push_back(charge_light_decoder_->GetLightChannel());
                        light_trigger_id_.push_back(disc_id);
                        light_header_tag_.push_back(charge_light_decoder_->GetLightHeaderTag());
                        light_word_tag_.push_back(charge_light_decoder_->GetLightWordTag());
                        light_frame_number_.push_back(charge_light_decoder_->GetLightFrameNumber());
                        light_frame_mod8_.push_back(charge_light_decoder_->GetLightFrameMod8());
                        light_sample_number_.push_back(charge_light_decoder_->GetLightSampleNumber());
                    }
                    charge_light_decoder_->LightWord = 0;
                    charge_light_decoder_->ResetAdcWordVector();
                    light_word_header_done = false;
                    reading_light_channel_roi = false;
                    tmp_counter = 0;
                };

                if (decoder::Decoder::LightRoiHeader1(word)) {
                    if (reading_light_channel_roi && light_word_header_done) {
                        push_light_roi();
                    }
                    charge_light_decoder_->LightWord = 0;
                    charge_light_decoder_->ResetAdcWordVector();
                    reading_light_channel_roi = true;
                    light_word_header_done = charge_light_decoder_->FemLightDecode(word);
                }
                else if (reading_light_channel_roi && !light_word_header_done) {
                    if (decoder::Decoder::LightRoiEnd(word)) {
                        charge_light_decoder_->LightWord = 0;
                        charge_light_decoder_->ResetAdcWordVector();
                        reading_light_channel_roi = false;
                        light_word_header_done = false;
                    } else {
                        light_word_header_done = charge_light_decoder_->FemLightDecode(word);
                    }
                }
                else if (decoder::Decoder::LightRoiEnd(word) && reading_light_channel_roi) {
                    // PDF: bits[13:12]==3 is the last ADC value of the readout,
                    // not a terminator to drop. Include the 12-bit sample.
                    charge_light_decoder_->DecodeAdcWord(word);
                    push_light_roi();
                }
                else if (reading_light_channel_roi && light_word_header_done) {
                    tmp_counter++;
                    charge_light_decoder_->DecodeAdcWord(word);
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

bool ProcessEvents::SkipOneEvent() {
    while (word_idx_ < file_num_words_) {
        const uint32_t word_32 = file_buffer_[word_idx_];
        word_idx_++;
        if (decoder::Decoder::IsEventStart(word_32)) {
            continue;
        }
        if (decoder::Decoder::IsEventEnd(word_32)) {
            if ((event_number_ % 500) == 0) {
                std::cout << "+++ Event [" << event_number_ << "] skip" << std::endl;
            }
            event_number_++;
            return true;
        }
    }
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

int ProcessEvents::SignedLow4Delta(uint32_t a, uint32_t b) {
    int d = static_cast<int>(a & 0xF) - static_cast<int>(b & 0xF);
    if (d > 8) d -= 16;
    if (d < -8) d += 16;
    return d;
}

void ProcessEvents::CheckExpectedFems() {
    if (expected_slots_.empty()) return;

    std::array<uint8_t, 32> slot_count{};
    for (const uint16_t slot : slot_number_v_) {
        if (slot < slot_count.size()) {
            slot_count[slot]++;
        } else {
            SetErrorBit(EventErrorBit::wrong_slot);
        }
    }

    for (const uint16_t slot : expected_slots_) {
        if (slot >= slot_count.size() || slot_count[slot] == 0) {
            SetErrorBit(EventErrorBit::missing_fem);
            break;
        }
    }

    for (size_t slot = 0; slot < slot_count.size(); ++slot) {
        if (slot_count[slot] == 0) continue;
        const bool expected = std::find(expected_slots_.begin(),
                                        expected_slots_.end(),
                                        static_cast<uint16_t>(slot))
                              != expected_slots_.end();
        if (!expected || slot_count[slot] > 1) {
            SetErrorBit(EventErrorBit::wrong_slot);
            break;
        }
    }
}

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

void ProcessEvents::CheckHeaderCounters() {
    if (slot_number_v_.empty()) return;
    const auto identity = [](uint32_t v) { return v; };
    const auto low4 = [](uint32_t v) -> uint32_t { return v & 0xF; };

    {
        uint32_t q_val = 0, l_val = 0;
        bool have_q = false, have_l = false, q_mismatch = false;
        find_q_and_l(slot_number_v_, event_number_v_, light_slot_,
                     identity, q_val, have_q, l_val, have_l, q_mismatch);
        if (q_mismatch) SetErrorBit(EventErrorBit::qfem_event_num_mismatch);
    }

    {
        uint32_t q_val = 0, l_val = 0;
        bool have_q = false, have_l = false, q_mismatch = false;
        find_q_and_l(slot_number_v_, event_frame_number_v_, light_slot_,
                     identity, q_val, have_q, l_val, have_l, q_mismatch);
        if (q_mismatch) SetErrorBit(EventErrorBit::qfem_frame_num_mismatch);
    }

    {
        uint32_t q_val = 0, l_val = 0;
        bool have_q = false, have_l = false, q_mismatch = false;
        find_q_and_l(slot_number_v_, trigger_frame_number_v_, light_slot_,
                     low4, q_val, have_q, l_val, have_l, q_mismatch);
        if (q_mismatch) SetErrorBit(EventErrorBit::qfem_trigger_num_mismatch);
    }

    {
        uint32_t q_val = 0, l_val = 0;
        bool have_q = false, have_l = false, q_mismatch = false;
        find_q_and_l(slot_number_v_, trigger_sample_v_, light_slot_,
                     identity, q_val, have_q, l_val, have_l, q_mismatch);
        if (q_mismatch) SetErrorBit(EventErrorBit::qfem_sample_num_mismatch);
    }
}

void ProcessEvents::CheckChannelCounts() {
    if (expected_charge_channels_per_fem_ > 0) {
        size_t num_q_fems = 0;
        for (const uint16_t slot : slot_number_v_) {
            if (slot != light_slot_) num_q_fems++;
        }
        const size_t expected = num_q_fems * expected_charge_channels_per_fem_;
        if (charge_channel_.size() != expected) {
            SetErrorBit(EventErrorBit::qfem_missing_channels);
        }
    }

    if (max_light_channel_ > 0) {
        for (const uint16_t ch : light_channel_) {
            if (ch >= max_light_channel_) {
                SetErrorBit(EventErrorBit::lfem_wrong_channels);
                break;
            }
        }
    }
}

void ProcessEvents::CheckUntypicalAdcCounts() {
    if (expected_charge_samples_ > 0) {
        for (const auto &ch : charge_adc_) {
            if (ch.size() != expected_charge_samples_) {
                SetErrorBit(EventErrorBit::qfem_untypical_adc_count);
                break;
            }
        }
    }
    bool zero_or_bad_len = false;
    for (const auto &roi : light_adc_) {
        const uint32_t n = static_cast<uint32_t>(roi.size());
        if (n < kLightRoiSamplesMin || n > kLightRoiSamplesMax) {
            zero_or_bad_len = true;
            break;
        }
    }
    bool overlap = false;
    uint32_t l_f = 0;
    bool have_l = false;
    for (size_t i = 0; i < slot_number_v_.size(); ++i) {
        if (slot_number_v_[i] == light_slot_) {
            l_f = event_frame_number_v_[i];
            have_l = true;
            break;
        }
    }
    struct Ival { uint16_t ch; int64_t a; int64_t b; };
    std::vector<Ival> iv;
    iv.reserve(light_adc_.size());
    for (size_t i = 0; i < light_adc_.size(); ++i) {
        const int64_t n = static_cast<int64_t>(light_adc_[i].size());
        if (n <= 0) continue;
        const int mod8 = static_cast<int>(light_frame_mod8_[i] & 0x7);
        const int local = have_l
            ? ((mod8 - static_cast<int>(l_f & 0x7) + 8) % 8)
            : mod8;
        const int64_t st = static_cast<int64_t>(light_sample_number_[i]);
        const int64_t a = static_cast<int64_t>(local) * static_cast<int64_t>(kLightTicksPerFrame) + st;
        iv.push_back({light_channel_[i], a, a + n});
    }
    for (size_t i = 0; i < iv.size() && !overlap; ++i) {
        for (size_t j = i + 1; j < iv.size(); ++j) {
            if (iv[i].ch != iv[j].ch) continue;
            if (iv[i].a < iv[j].b && iv[j].a < iv[i].b) {
                overlap = true;
                break;
            }
        }
    }
    if (zero_or_bad_len || overlap) {
        SetErrorBit(EventErrorBit::lfem_untypical_adc_count);
    }
}

void ProcessEvents::CheckLightRoiInconsistent() {
    // ROI frame_mod8 is 3 bits. Unfolded onto this event's L-FEM f# (Header4,
    // readout-window start): local = (frame_mod8 - (f# & 7) + 8) % 8.
    // Light window is 4 frames [t#-1 .. t#+2] = [f# .. f#+3] because Q/L
    // t# = f#+1. Frame wrap is required (mod 8); this +8 is not the t# ±8
    // nibble splice. start_sample is the 64 MHz tick inside the ROI's own
    // frame and must lie in [0, 8192). FEMHeader6 s# is 2 MHz and is not
    // compared here.
    uint32_t l_f = 0;
    bool have_l = false;
    for (size_t i = 0; i < slot_number_v_.size(); ++i) {
        if (slot_number_v_[i] == light_slot_) {
            l_f = event_frame_number_v_[i];
            have_l = true;
            break;
        }
    }
    if (!have_l || light_adc_.empty()) return;

    const int f3 = static_cast<int>(l_f & 0x7);
    for (size_t i = 0; i < light_adc_.size(); ++i) {
        const int mod8 = static_cast<int>(light_frame_mod8_[i] & 0x7);
        const int local = (mod8 - f3 + 8) % 8;
        if (local >= kLightWindowFrames) {
            SetErrorBit(EventErrorBit::lfem_roi_inconsistent);
            return;
        }
        if (static_cast<uint32_t>(light_sample_number_[i]) >= kLightTicksPerFrame) {
            SetErrorBit(EventErrorBit::lfem_roi_inconsistent);
            return;
        }
    }
}

void ProcessEvents::CheckStuckChargeChannels() {
    for (const auto &ch : charge_adc_) {
        if (ch.empty()) continue;
        const uint16_t v0 = ch[0];
        bool all_same = true;
        for (size_t i = 1; i < ch.size(); ++i) {
            if (ch[i] != v0) {
                all_same = false;
                break;
            }
        }
        if (!all_same) continue;
        SetErrorBit(EventErrorBit::qfem_stuck_channel);
        return;
    }
}

ProcessEvents::LagStamp ProcessEvents::SnapshotLagStamp() const {
    LagStamp s;
    for (size_t i = 0; i < slot_number_v_.size(); ++i) {
        if (slot_number_v_[i] == light_slot_) {
            s.l_e = event_number_v_[i];
            s.l_f = event_frame_number_v_[i];
            s.l_t = trigger_frame_number_v_[i];
            s.l_s = trigger_sample_v_[i];
            s.have_l = true;
        } else if (!s.have_q) {
            s.q_e = event_number_v_[i];
            s.q_f = event_frame_number_v_[i];
            s.q_t = trigger_frame_number_v_[i];
            s.q_s = trigger_sample_v_[i];
            s.have_q = true;
        }
    }
    s.have_l_adc = decode_payload_ ? !light_adc_.empty() : true;
    return s;
}

ProcessEvents::LagFieldMatch ProcessEvents::MatchLagPair(size_t q_idx, int n) const {
    LagFieldMatch m;
    if (n < 0) return m;
    const size_t j = q_idx + static_cast<size_t>(n);
    if (q_idx >= lag_hist_.size() || j >= lag_hist_.size()) return m;
    const LagStamp &q = lag_hist_[q_idx];
    const LagStamp &lh = lag_hist_[j];
    const size_t ia = (n == 0) ? q_idx : (q_idx + static_cast<size_t>(n) - 1);
    if (ia >= lag_hist_.size()) return m;
    const LagStamp &la = lag_hist_[ia];
    if (!q.have_q || !lh.have_l || !la.have_l) return m;
    m.e = (lh.l_e == q.q_e);
    const int dt = SignedLow4Delta(lh.l_t, q.q_t);
    m.t = (dt == 0 || dt == 8 || dt == -8);
    m.s = (lh.l_s == q.q_s);
    m.f = (la.l_f == q.q_f);
    m.adc = la.have_l_adc;
    return m;
}

void ProcessEvents::ResolveLightLag() {
    if (light_lag_ >= 0 || lag_hist_.size() < 2) return;
    int found = -1;
    const int j = static_cast<int>(lag_hist_.size()) - 1;
    for (int n = 0; n <= j && n <= kMaxLightLag; ++n) {
        if (MatchLagPair(0, n).all()) found = n;
    }
    if (found >= 0) light_lag_ = found;
}

void ProcessEvents::CheckLaggedLightCounters() {
    if (compare_q_fems_only_) return;
    ResolveLightLag();
    if (light_lag_ < 0) return;
    const int n = light_lag_;
    const int j = static_cast<int>(lag_hist_.size()) - 1;
    if (j < n) return;
    const size_t i = static_cast<size_t>(j - n);
    const LagFieldMatch m = MatchLagPair(i, n);
    if (m.all()) return;

    // Current n failed: retry auto-match from n+1, n+2, ... First full
    // match wins. If none match, keep n; this event (and later ones, if
    // they also fail) flag the fields that do not pair.
    int found = -1;
    for (int n2 = n + 1; n2 <= kMaxLightLag && j >= n2; ++n2) {
        if (MatchLagPair(static_cast<size_t>(j - n2), n2).all()) {
            found = n2;
            break;
        }
    }
    if (found >= 0) {
        light_lag_ = found;
    }
    if (!m.e) SetErrorBit(EventErrorBit::lfem_event_num_mismatch);
    if (!m.f) SetErrorBit(EventErrorBit::lfem_frame_num_mismatch);
    if (!m.t) SetErrorBit(EventErrorBit::lfem_trigger_num_mismatch);
    if (!m.s) SetErrorBit(EventErrorBit::lfem_sample_num_mismatch);
}

void ProcessEvents::CheckEventNumberGap() {
    // Per-slot e# vs previous event of the SAME slot. A jump fires bit 32
    // on that event only; the next event is +1 from the new value. If four
    // FEMs jump by the same Δ, any-slot and all-four are the same (one
    // event). If they jump by different Δ, bit 32 still fires once, but
    // Q-Q e# (bit 4) / lagged L-Q e# (bit 5) stay on. L lag does not skip L.e.
    for (size_t i = 0; i < slot_number_v_.size(); ++i) {
        const uint16_t slot = slot_number_v_[i];
        if (slot >= prev_event_number_by_slot_.size()) continue;
        const int64_t e = static_cast<int64_t>(event_number_v_[i]);
        int64_t &prev = prev_event_number_by_slot_[slot];
        if (prev >= 0 && e != prev + 1) {
            SetErrorBit(EventErrorBit::event_number_gap);
        }
        prev = e;
    }
}

void ProcessEvents::CheckFemHeaders() {
    const auto &h1 = charge_light_decoder_->fem_header1_t;
    const auto &h2 = charge_light_decoder_->fem_header2_t;
    const auto &h3 = charge_light_decoder_->fem_header3_t;
    const auto &h4 = charge_light_decoder_->fem_header4_t;
    const auto &h5 = charge_light_decoder_->fem_header5_t;
    const auto &h6 = charge_light_decoder_->fem_header6_t;

    if (h1.event_start != 0xFFFF) {
        SetErrorBit(EventErrorBit::missing_fem);
    }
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

void ProcessEvents::CheckFemAdcCount() {
    if (num_adc_word_v_.empty()) return;
    const uint32_t expected = num_adc_word_v_.back() + 1;
    if (current_fem_adc_word_count_ == expected) return;
    if (slot_number_v_.back() == light_slot_) {
        SetErrorBit(EventErrorBit::lfem_adc_count_mismatch);
    } else {
        SetErrorBit(EventErrorBit::qfem_adc_count_mismatch);
    }
}

void ProcessEvents::CheckFemChecksum() {
    if (check_sum_v_.empty()) return;
    const bool is_light = (slot_number_v_.back() == light_slot_);
    const uint32_t sum = is_light
                           ? (current_fem_checksum_ - last_payload_word_)
                           : current_fem_checksum_;
    if ((sum & 0xFFFFFFu) == (check_sum_v_.back() & 0xFFFFFFu)) return;
    if (is_light) {
        SetErrorBit(EventErrorBit::lfem_checksum_mismatch);
    } else {
        SetErrorBit(EventErrorBit::qfem_checksum_mismatch);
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

#ifdef USE_PYBIND11
    // Numpy cannot handle ragged arrays. Pad a copy only for the pybind
    // dict; EventStruct keeps the true ROI lengths for C++ metrics.
    std::vector<std::vector<uint16_t>> light_adc_rect = light_adc_;
    size_t max_size = 0;
    for (const auto & roi : light_adc_rect) {
        max_size = std::max(max_size, roi.size());
    }
    for (auto & roi : light_adc_rect) {
        roi.resize(max_size, UINT16_MAX);
    }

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
    fem_dict_["light_adc_words"] = vector_to_numpy_array_2d(light_adc_rect);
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

