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
    // Bits 1-15 are reserved for event-level / cross-FEM checks.
    // Bits 16-31 are reserved for decoder/word-level checks.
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
        trig_event_mismatch    = 3,  // trigger# or event# differs across FEMs
        frame_sample_mismatch  = 4,  // frame# or sample# differs across FEMs
        missing_channels       = 5,  // a FEM did not deliver all its channels
        adc_count_mismatch     = 6,  // ADC word count != FEMHeader2 num_adc_words
        // --- decoder/word-level checks (bits 16-32) ---
        bad_header_tag         = 16, // FEM header high nibble != 0xF
        checksum_mismatch      = 17,
        dma_timeout            = 18,
    };

    explicit ProcessEvents(uint16_t light_slot, bool use_charge_roi, const std::vector<uint16_t> &channel_threshold, bool skip_beam_roi);
    ~ProcessEvents();

    bool OpenFile(const std::string &file_name);
    bool GetNumEvents(size_t num_events);
    bool GetEvent();

    void FillFemDict();
    void SetFemData();
    void ClearFemVectors();
    void ReconstructLightWaveforms();
    void ChargeRoi(uint16_t channel, const std::vector<uint16_t> &charge_words);
    void UseEventStride(const bool use_event_stride) { use_event_stride_ = use_event_stride; }
    void SetEventStride(const size_t event_stride) { event_stride_ = event_stride; }
    EventStruct &GetEventStruct() { return event_struct_; }
    std::vector<uint32_t> GetBinaryData(size_t num_words);
    bool IsFileOpen(const std::string &file_name) { return file_name == open_file_name_; }
    void RestartFile();

    // Data-format error reporting. `getErrorBitword()` returns the bitword
    // for the last event produced by GetEvent(). `clearErrorBitword()` is
    // normally not needed by callers (GetEvent clears it automatically) but
    // is provided so external code can reset between manual checks.
    uint32_t getErrorBitword() const { return error_bitword_; }
    void clearErrorBitword() { error_bitword_ = 0; }

    // Configure the set of slot numbers that every event is expected to
    // contain. If never called the expected-slot set is empty and the
    // missing_fem / wrong_slot checks are skipped. Used by the
    // missing_fem / wrong_slot checks.
    void SetExpectedSlots(const std::vector<uint16_t> &slots) { expected_slots_ = slots; }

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

    // If set to false, only decode every N events (based on event start/end)
    bool use_event_stride_ = false;
    size_t event_stride_ = 1;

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

    // Per-event error bitword. Bit definitions are in EventErrorBits.
    // Cleared at the start of every GetEvent() call.
    uint32_t error_bitword_ = 0;

    // Slots expected in every event. Empty by default; the caller must set
    // it via SetExpectedSlots() to enable the missing_fem / wrong_slot
    // checks.
    std::vector<uint16_t> expected_slots_;

    // Helper: set the bit corresponding to `b` in error_bitword_. The
    // enumerator value is the 1-based bit position (so bit (b-1) is set).
    void SetErrorBit(EventErrorBit b) {
        error_bitword_ |= (1u << (static_cast<uint32_t>(b) - 1u)); // set bit b-1 to 1 (b in [1, 32])
    }

    // --- per-event check helpers (run at end of GetEvent) ---
    // Each helper inspects the just-decoded event and sets the appropriate
    // bit(s) in error_bitword_. Keeping them as small private methods makes
    // it easy to add new checks without touching the main GetEvent() loop.
    void CheckExpectedFems();
    void CheckTrigAndEventNumber();
    void CheckFrameAndSampleNumber();

};



#endif //PROCESS_EVENTS_H
