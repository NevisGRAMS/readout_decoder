//
// Created by Jon Sensenig on 3/14/25.
//

#ifndef PROCESS_EVENTS_H
#define PROCESS_EVENTS_H

#include "charge_light_decoder.h"
#include <string>
#include <iostream>
#include <memory>
#include <vector>
#include <array>

#ifdef USE_PYBIND11
    #include "process_events_py.h"
#endif

struct EventStruct {
    // Charge
    std::vector<uint16_t> charge_channel;
    std::vector<std::vector<uint16_t>> charge_adc;
    std::vector<std::vector<uint16_t>> charge_adc_idx;
    // Light
    std::vector<uint16_t> light_channel;
    std::vector<uint8_t> light_trigger_id;
    std::vector<uint8_t> light_header_tag;
    std::vector<uint8_t> light_word_tag;
    std::vector<uint32_t> light_frame_number;
    std::vector<uint8_t> light_frame_mod8;
    std::vector<uint16_t> light_sample_number; // 32b
    std::vector<std::vector<uint16_t>> light_adc;
    // FEM data
    std::vector<uint16_t> slot_number;
    std::vector<uint32_t> num_adc_word;
    std::vector<uint32_t> event_number; //32b
    std::vector<uint32_t> event_frame_number; //32b
    std::vector<uint32_t> trigger_frame_number; //32b
    std::vector<uint32_t> check_sum; //32b
    std::vector<uint32_t> trigger_sample; //32b

    void clear_event() {
        // Charge
        charge_channel.clear();
        charge_adc.clear();
        charge_adc_idx.clear();
        // Light
        light_channel.clear();
        light_trigger_id.clear();
        light_header_tag.clear();
        light_word_tag.clear();
        light_frame_number.clear();
        light_frame_mod8.clear();
        light_sample_number.clear(); // 32b
        light_adc.clear();
        // FEM data
        slot_number.clear();
        num_adc_word.clear();
        event_number.clear(); //32b
        event_frame_number.clear(); //32b
        trigger_frame_number.clear(); //32b
        check_sum.clear(); //32b
        trigger_sample.clear(); //32b
    }
};

class ProcessEvents {
public:
    // Per-event data-format bits. Enumerator = 1-based bit in error_bitword_
    // (LSB = bit 1). Cleared at the start of each GetEvent().
    // 0x4001: OR in error_bit_word, optional counts in error_bit_words.
    // 0x4005: this event in event_error_bit_word.
    enum class EventErrorBit : uint32_t {
        // 1-based (LSB = bit 1). Goal: flag events that will be hard to match
        // offline; a lag/glitch that auto-match can still pair is OK to count.
        // --- FEM headers ---
        missing_fem = 1,  // expected slot absent, or a FEM's 6-word header incomplete / Header1 low-16 != 0xFFFF
        wrong_slot = 2,   // slot not in expected set, or an expected slot appears more than once (absence is bit 1)
        bad_header_tag = 3, // any of the 11 header nibbles != 0xF
        qfem_event_num_mismatch = 4,  // Q-FEM FEMHeader3 e# not all equal
        lfem_event_num_mismatch = 5,  // L[i+n].e != Q[i].e (n = auto L_lag from evt0; on fail retry n+1..)
        qfem_frame_num_mismatch = 6,  // Q-FEM FEMHeader4 f# not all equal; f# = readout-window start, Q t# = f#+1
        lfem_frame_num_mismatch = 7,  // L[i+n-1].f != Q[i].f
        qfem_trigger_num_mismatch = 8, // Q-FEM t# low-4b not all equal (Header6; only 4b on the wire)
        lfem_trigger_num_mismatch = 9, // L[i+n].t4 vs Q[i].t4 not in {0, ±8} (±8 is 4-bit nibble splice, not frame wrap)
        qfem_sample_num_mismatch = 10, // Q-FEM FEMHeader6 s# not all equal (2 MHz, in-frame)
        lfem_sample_num_mismatch = 11, // L[i+n].s != Q[i].s
        fem_status_warning = 12, // FEMHeader1 overflow|full: onboard FEM buffer not drained (rate / XMIT-DMA); overflow = samples lost, full = about to drop
        // 13-16 reserved
        // --- ADC / ROI payload ---
        qfem_adc_count_mismatch = 17, // Q: 16b payload words != Header2 + 1
        lfem_adc_count_mismatch = 18, // L: 16b payload words != Header2 + 1
        qfem_checksum_mismatch = 19,  // Q: payload checksum != Header5
        lfem_checksum_mismatch = 20,  // L: payload checksum != Header5 (excludes closing 0xC000)
        qfem_missing_channels = 21,   // a Q-FEM did not yield 64 channels
        lfem_wrong_channels = 22,     // a light ROI channel id >= 36
        qfem_untypical_adc_count = 23, // a charge channel length != 763
        lfem_untypical_adc_count = 24, // light ROI length not in [128, 512], or two ROIs on the same channel overlap in time (nominal length is 257-260, not merged 256)
        lfem_roi_inconsistent = 25,   // ROI frame_mod8 not in 4-frame window [L.f#, L.f#+3] (mod 8 wrap); 64 MHz start_sample not in [0, 8192)
        qfem_stuck_channel = 26,      // a charge channel is the same ADC value for every sample (any constant)
        // 27-31 reserved
        event_number_gap = 32, // any slot: e# vs previous event of that slot != +1 (one-time jump; later +1 from the new value is fine)
    };

    explicit ProcessEvents(uint16_t light_slot, bool use_charge_roi, const std::vector<uint16_t> &channel_threshold, bool skip_beam_roi);
    ~ProcessEvents();

    bool OpenFile(const std::string &file_name);
    void CloseFile();
    bool GetNumEvents(size_t num_events);
    bool GetEvent();
    // Scan to the next EventEnd without FEM/ADC decode. Increments event index.
    bool SkipOneEvent();
    // Index of the next event GetEvent()/SkipOneEvent() will consume (0-based).
    size_t NextEventIndex() const { return event_number_; }

    void FillFemDict();
    void SetFemData();
    void ClearFemVectors();
    void ReconstructLightWaveforms();
    void ChargeRoi(uint16_t channel, const std::vector<uint16_t> &charge_words);
    void UseEventStride(const bool use_event_stride) { use_event_stride_ = use_event_stride; }
    void SetEventStride(const size_t event_stride) { event_stride_ = event_stride == 0 ? 1 : event_stride; }
    // Headers + EventStart/End only: skip ADC/ROI unpack. Used by auto L_lag
    // match (event_frame from FEM headers). LoadEventsForFullEvent must leave
    // this true so the 1–3 payload events are fully decoded.
    void SetDecodePayload(const bool decode_payload) { decode_payload_ = decode_payload; }
    bool GetDecodePayload() const { return decode_payload_; }
    EventStruct &GetEventStruct() { return event_struct_; }
    std::vector<uint32_t> GetBinaryData(size_t num_words);
    bool IsFileOpen(const std::string &file_name) { return file_name == open_file_name_; }
    void RestartFile();
    // Index of the event most recently returned by GetEvent() (0-based).
    size_t GetLastEventIndex() const { return event_number_ > 0 ? event_number_ - 1 : 0; }

    // Data-format error reporting. `getErrorBitword()` returns the bitword
    // for the last event produced by GetEvent(). `clearErrorBitword()` is
    // normally not needed by callers (GetEvent clears it automatically) but
    // is provided so external code can reset between manual checks.
    uint32_t getErrorBitword() const { return error_bitword_; }
    void clearErrorBitword() { error_bitword_ = 0; }

    // Configure the set of slot numbers that every event is expected to
    // contain. Used by the missing_fem / wrong_slot checks; if never
    // called both checks are skipped.
    void SetExpectedSlots(const std::vector<uint16_t> &slots) { expected_slots_ = slots; }

    // Unused by lag matching; kept so callers that set -1 still compile.
    void SetLightEventNumberOffset(int32_t off) { light_event_number_offset_ = off; }
    void SetCompareQFemsOnly(bool v) { compare_q_fems_only_ = v; }
    int GetLightLag() const { return light_lag_; }
    void SetExpectedChargeSamples(uint32_t n) { expected_charge_samples_ = n; }
    void SetExpectedLightRoiSamples(uint32_t n) { expected_light_roi_samples_ = n; }

    // Configure how many channels every Q-FEM should report per event
    // (qfem_missing_channels). Default 64. Set 0 to disable.
    // Set to 0 to disable the Q-FEM channel-count check.
    void SetExpectedChargeChannelsPerFem(uint16_t n) {
        expected_charge_channels_per_fem_ = n;
    }

    // Configure the maximum valid L-FEM channel index (lfem_wrong_channels).
    // hardware has a fixed PMT count; out-of-range channel IDs almost
    // always indicate a decoding misalignment). Default 36 to match
    // the L-FEM channel count quoted in the data-format checklist.
    // Set to 0 to disable the L-FEM channel-range check.
    void SetMaxLightChannel(uint16_t n) { max_light_channel_ = n; }

#ifdef USE_PYBIND11
    // For each FEM fill a python dictionary
    py::dict event_dict_;

    pybind11::dict GetEventDict() { return event_dict_; };
    pybind11::array_t<double> ReconstructLightAxis();
#endif

private:

    bool process_event_;
    bool use_charge_roi_;
    static constexpr size_t num_light_channels_ = 32;

    // If true, GetEvent() fast-skips unselected events (EventStart→EventEnd only)
    // and fully decodes every Nth event (event_number_ % event_stride_ == 0).
    bool use_event_stride_ = false;
    size_t event_stride_ = 1;
    // If false, GetEvent() still walks 32-bit words to EventEnd but does not
    // unpack ADC/ROI (and skips payload-dependent error checks).
    bool decode_payload_ = true;

    std::unique_ptr<decoder::Decoder> charge_light_decoder_;
    FILE *data_file_{};
    // mmap of the .dat (demand-paged). LBW stops after n_event so only the
    // prefix is faulted in; we do not fread the whole file into RAM.
    uint32_t *file_buffer_{};
    size_t file_map_bytes_ = 0;
    std::string open_file_name_;

    size_t file_num_words_{};
    size_t word_idx_ = 0;
    size_t binary_32b_word_counter_ = 0;

    // Charge ADC arrays
    size_t event_number_ = 0;
    size_t charge_channel_number_ = 0;
    size_t light_roi_number_ = 0;
    uint16_t light_slot_ = 0;
    std::vector<uint16_t> channel_threshold_;
    bool skip_beam_roi_;

    std::array<std::array<uint16_t, 595>, 64> charge_adc_arr_{};
    std::vector<std::vector<uint16_t>> charge_adc_{};
    std::vector<std::vector<uint16_t>> charge_adc_idx_{};
    std::vector<std::vector<uint16_t>> light_adc_{};
    std::vector<uint16_t> charge_channel_{};
    std::vector<uint16_t> light_channel_{};
    std::vector<uint8_t> light_trigger_id_{};
    std::vector<uint8_t> light_header_tag_{};
    std::vector<uint8_t> light_word_tag_{};
    std::vector<uint32_t> light_frame_number_{};
    std::vector<uint8_t> light_frame_mod8_{};
    std::vector<uint16_t> light_sample_number_{}; // 32b
    std::vector<std::vector<uint16_t>> channel_full_waveform_{};
    std::vector<std::vector<size_t>> channel_full_axis_{};

    // FEM data
    std::vector<uint16_t> slot_number_v_;
    std::vector<uint32_t> num_adc_word_v_;
    std::vector<uint32_t> event_number_v_; //32b
    std::vector<uint32_t> event_frame_number_v_; //32b
    std::vector<uint32_t> trigger_frame_number_v_; //32b
    std::vector<uint32_t> check_sum_v_; //32b
    std::vector<uint32_t> trigger_sample_v_; //32b

    // The event struct for when using within C++
    EventStruct event_struct_{};

    // Per-event error bitword. Bit definitions are in EventErrorBit.
    // Cleared at the start of every GetEvent() call.
    uint32_t error_bitword_ = 0;

    // Slots expected in every event. Empty by default; the caller must set
    // it via SetExpectedSlots() to enable the missing_fem / wrong_slot
    // checks.
    std::vector<uint16_t> expected_slots_;

    int32_t light_event_number_offset_ = -1;
    bool compare_q_fems_only_ = false;

    uint16_t expected_charge_channels_per_fem_ = 64;
    uint16_t max_light_channel_ = 36;
    uint32_t expected_charge_samples_ = 763;
    uint32_t expected_light_roi_samples_ = 0; // unused; bit 24 uses 128..512

    static constexpr int kMaxLightLag = 8;
    static constexpr uint32_t kLightTicksPerFrame = 8192;
    static constexpr int kLightWindowFrames = 4;
    static constexpr uint32_t kLightRoiSamplesMin = 128;
    static constexpr uint32_t kLightRoiSamplesMax = 512;

    struct LagStamp {
        uint32_t q_e = 0, q_f = 0, q_t = 0, q_s = 0;
        uint32_t l_e = 0, l_f = 0, l_t = 0, l_s = 0;
        bool have_q = false, have_l = false, have_l_adc = false;
    };
    struct LagFieldMatch {
        bool e = false, t = false, s = false, f = false, adc = false;
        bool all() const { return e && t && s && f && adc; }
    };
    std::vector<LagStamp> lag_hist_{};
    int light_lag_ = -1; // -1 = not yet auto-matched from evt0

    uint32_t current_fem_adc_word_count_ = 0;
    uint32_t current_fem_checksum_ = 0;
    uint16_t last_payload_word_    = 0;

    void SetErrorBit(EventErrorBit b) {
        error_bitword_ |= (1u << (static_cast<uint32_t>(b) - 1u));
    }

    static int SignedLow4Delta(uint32_t a, uint32_t b);

    void CheckExpectedFems();       // 1, 2
    void CheckHeaderCounters();     // 4, 6, 8, 10 (Q-Q only)
    void CheckChannelCounts();      // 21, 22
    void CheckUntypicalAdcCounts(); // 23, 24
    void CheckLightRoiInconsistent(); // 25
    void CheckStuckChargeChannels();  // 26
    void CheckEventNumberGap();     // 32
    void CheckFemHeaders();         // 1 (0xFFFF), 3, 12
    void CheckFemAdcCount();        // 17, 18
    void CheckFemChecksum();        // 19, 20
    LagStamp SnapshotLagStamp() const;
    LagFieldMatch MatchLagPair(size_t q_idx, int n) const;
    void ResolveLightLag();
    void CheckLaggedLightCounters(); // 5, 7, 9, 11
    void UnmapFileBuffer();

    // Per-slot previous FEMHeader3 e#. -1 = first time this slot is seen.
    std::array<int64_t, 32> prev_event_number_by_slot_{};

};



#endif //PROCESS_EVENTS_H
