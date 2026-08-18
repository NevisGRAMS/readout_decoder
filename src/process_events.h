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
    // Per-event data-format error bits. Each enumerator is the 1-based bit
    // position inside `error_bitword_`. The bitword is cleared at the start
    // of every GetEvent() call, so it reflects the status of the most
    // recently decoded event.
    //
    // LBW 0x4001 always carries OR (`error_bit_word`). Per-bit counts
    // (`error_bit_words`) are optional (LBW_ERROR_BIT_COUNTS env; omitted when off).
    // Full-event 0x4005 carries this event's word as `event_error_bit_word`.
    // Enum values 1-15 are reserved for event-level / cross-FEM checks.
    // Enum values 16-32 are reserved for decoder/word-level checks.
    // (Matches the bit-numbering convention used by tpc_readout_monitor.h
    //  so that this bitword can later be OR-ed into a system-wide monitor
    //  word.)
    //
    // Declared as `enum class` to force qualified names everywhere
    // (e.g. EventErrorBit::missing_fem) so it is always obvious where the
    // identifier comes from.
    enum class EventErrorBit : uint32_t {
        // --- event-level checks (bits 1-15) ---
        missing_fem            = 1,  // not all expected FEMs present in event
        wrong_slot             = 2,  // a slot outside the expected set was seen
        event_number_mismatch  = 3,  // FEMHeader3 event_number not consistent
        event_frame_mismatch   = 4,  // FEMHeader4 event_frame# not consistent
        trig_frame_mismatch    = 5,  // FEMHeader6 trig_frame# low 4b not consistent
        trig_sample_mismatch   = 6,  // FEMHeader6 trig_sample# not consistent
        missing_channels       = 7,  // a FEM did not deliver all its channels
        adc_count_mismatch     = 8,  // ADC word count != FEMHeader2 num_adc_words
        fem_status_warning     = 9,  // FEMHeader1.overflow or .full asserted on any FEM
        event_number_gap       = 10, // event_number jumped by !=1 vs previous event
        // --- decoder/word-level checks (bits 16-32) ---
        bad_header_tag         = 16, // any of the 11 header-tag nibbles (bits 12-15
                                     // of each header 16b word) is not 0xF on any FEM
        checksum_mismatch      = 17,
        dma_timeout            = 18,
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

    // Configure the L-vs-Q offset for FEMHeader3 event_number. This is a
    // FIXED hardware offset (the L-FEM event_number is always behind the
    // Q-FEMs by the same amount in a given run; observed -1 in
    // pGRAMS_bin_441_0.dat). Default -1; set to 0 if the hardware is
    // reconfigured to tick in lockstep.
    void SetLightEventNumberOffset(int32_t off) { light_event_number_offset_ = off; }

    // Configure the ALLOWED RANGE for L-vs-Q FEMHeader4 event_frame#:
    //   light_event_frame_offset_min_ <= L_event_frame# - Q_event_frame#
    //                                  <= light_event_frame_offset_max_
    // A range (not a single offset) is needed because the L-FEM's
    // event_frame# can land anywhere inside the Q-FEM readout window:
    // the Q-FEMs span ~4 frames around the trigger (pre+trigger+post),
    // so a span of 4 distinct values is physically expected.
    // Defaults [+1, +1] reproduce the strict single-offset behavior;
    // call this with e.g. (-1, +2) to allow the full 4-frame window.
    // SetLightEventFrameOffset(int) is a convenience that sets both
    // bounds to the same value.
    void SetLightEventFrameOffset(int32_t off) {
        light_event_frame_offset_min_ = off;
        light_event_frame_offset_max_ = off;
    }
    void SetLightEventFrameOffsetRange(int32_t lo, int32_t hi) {
        light_event_frame_offset_min_ = lo;
        light_event_frame_offset_max_ = hi;
    }

    // When true, every L-vs-Q FEM-header comparison is skipped
    // (event_number, event_frame#, trig_frame#, trig_sample#); only
    // Q-FEM internal consistency is enforced. Use this to verify that
    // the Q-FEMs are clean while debugging known L-FEM oddities (timing
    // drift around frame boundaries, observed "L lags by one event"
    // anomaly, etc.). Default false (all comparisons active).
    void SetCompareQFemsOnly(bool v) { compare_q_fems_only_ = v; }

    // Configure the trig_sample# CIRCULAR-distance tolerance check.
    // The FEM trig_sample# is compared across FEMs on the
    // [0, samples_per_frame) ring using the shorter wrap-around
    // distance, so that e.g. (sample=255) and (sample=0) are treated as
    // 1 sample apart -- this absorbs the frame-boundary case where one
    // FEM crosses into the next frame and the other does not. The
    // check fires when that circular distance exceeds
    // trig_sample_tolerance_ samples.
    //
    // samples_per_frame defaults to 256 (standard TPC frame size,
    // 2^8 samples at 2 MHz). Set to 0 to disable the trig_sample#
    // check entirely.
    // tolerance defaults to 0 (strict equality, since L vs Q is
    // observed to be bit-exact in clean events). Loosen via this
    // setter if per-FEM hardware trigger-input latency becomes
    // significant in a future configuration.
    void SetSamplesPerFrame(uint32_t spf)         { samples_per_frame_ = spf; }
    void SetTrigSampleTolerance(uint32_t samples) { trig_sample_tolerance_ = samples; }

    // Configure how many channels every Q-FEM should report per event
    // (used by the missing_channels check). Default 64 (full TPC FEM).
    // Set to 0 to disable the Q-FEM channel-count check.
    void SetExpectedChargeChannelsPerFem(uint16_t n) {
        expected_charge_channels_per_fem_ = n;
    }

    // Configure the maximum valid L-FEM channel index. Any decoded
    // light channel >= this value sets the missing_channels bit (the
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
    std::unique_ptr<uint32_t[]> file_buffer_{};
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

    // Fixed offsets between L-FEM and Q-FEM header counters that are NOT
    // trigger-synchronous (see SetLightEventNumberOffset /
    // SetLightEventFrameOffset). Defaults match the behavior observed in
    // pGRAMS_bin_441_0.dat.
    int32_t light_event_number_offset_     = -1;
    int32_t light_event_frame_offset_min_  = +1;
    int32_t light_event_frame_offset_max_  = +1;

    // If true, all L-vs-Q FEM-header comparisons are skipped (see
    // SetCompareQFemsOnly). Default false.
    bool compare_q_fems_only_ = false;

    // trig_sample# circular-distance tolerance parameters (see
    // SetSamplesPerFrame / SetTrigSampleTolerance). Default tolerance 0
    // (strict equality on the [0, samples_per_frame) ring) -- in the
    // observed pGRAMS data Q-FEM and L-FEM agree bit-exactly on
    // trig_sample# for every event except L-stuck anomalies and the
    // ~2/5000 boundary-jitter cases, so any nonzero diff is a real
    // anomaly worth flagging.
    uint32_t samples_per_frame_     = 256;
    uint32_t trig_sample_tolerance_ = 0;

    // Channel-count expectations used by the missing_channels check
    // (see SetExpectedChargeChannelsPerFem / SetMaxLightChannel).
    uint16_t expected_charge_channels_per_fem_ = 64;
    uint16_t max_light_channel_ = 36;

    // Running count of 16-bit ADC payload words for the CURRENT FEM,
    // used by the adc_count_mismatch check. Reset at every event start
    // and after each FEM's headers are decoded; compared to the
    // FEMHeader2 num_adc_words value when the next FEM's headers (or
    // event_end) arrive.
    uint32_t current_fem_adc_word_count_ = 0;

    // Running checksum of every 16-bit payload word for the CURRENT
    // FEM, and the most-recently-added word (the closing channel-end
    // marker, kept so L-FEM can exclude it). Reset alongside
    // current_fem_adc_word_count_; consumed by CheckFemChecksum.
    uint32_t current_fem_checksum_ = 0;
    uint16_t last_payload_word_    = 0;

    // Helper: set the bit corresponding to `b` in error_bitword_. The
    // enumerator value is the 1-based bit position (so bit (b-1) is set).
    void SetErrorBit(EventErrorBit b) {
        error_bitword_ |= (1u << (static_cast<uint32_t>(b) - 1u)); // set bit b-1 to 1 (b in [1, 32])
    }

    // --- data-format check helpers ---
    // Each helper sets the appropriate bit(s) in error_bitword_. The first
    // five operate on the whole event and run at event_end from GetEvent().
    // CheckFemHeaders runs every time a new FEM's 6 headers have just been
    // decoded (it inspects the current FEMHeader1..6 state) and sets both
    // fem_status_warning AND bad_header_tag.
    // CheckFemAdcCount runs at every FEM boundary AND at event_end (it
    // verifies the FEM whose ADC payload just ended). See implementations
    // for details.
    void CheckExpectedFems();         // -> missing_fem, wrong_slot
    void CheckTrigAndEventNumber();   // -> event_number_mismatch, trig_frame_mismatch
    void CheckFrameAndSampleNumber(); // -> event_frame_mismatch, trig_sample_mismatch
    void CheckChannelCounts();        // -> missing_channels
    void CheckEventNumberGap();       // -> event_number_gap
    void CheckFemHeaders();           // -> fem_status_warning, bad_header_tag
    void CheckFemAdcCount();          // -> adc_count_mismatch
    void CheckFemChecksum();          // -> checksum_mismatch

    // Q-FEM event_number observed at the end of the previous event, used
    // by CheckEventNumberGap to detect dropped events. -1 means "no
    // previous event yet" (first event of the file or just after
    // RestartFile()) and disables the gap check for this event.
    int64_t prev_q_event_number_ = -1; // operates on a single FEM at a time

};



#endif //PROCESS_EVENTS_H
