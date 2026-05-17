#include <array>
#include <iostream>
#include <string>
#include "src/process_events.h"
// #include <pybind11/embed.h>

int main(int argc, char *argv[]) {

    // Usage: run_raw_decoder <data_file.dat> [num_events]
    //   num_events defaults to 3 if not supplied.
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <data_file.dat> [num_events]\n"
                  << "Example: " << argv[0]
                  << " /home/pgrams/data_for_yinrui/pGRAMS_bin_441_0.dat 100\n";
        return 1;
    }
    const std::string filename = argv[1];
    const size_t num_events = (argc >= 3)
                                ? static_cast<size_t>(std::stoul(argv[2]))
                                : 3;

    // Make sure the python interpreter is initialized
    // py::scoped_interpreter guard;

    const uint16_t light_slot = 16;
    const bool use_charge_roi = false;
    const std::vector<uint16_t> channel_threshold(64, 0);
    const bool skip_beam_roi = false;
    ProcessEvents events(light_slot, use_charge_roi, channel_threshold, skip_beam_roi);

    // Slot numbers every event is expected to contain. The 3 Q-FEM
    // slots come from the run configuration (matched against the first
    // FEM header of pGRAMS_bin_441_0.dat); update for other runs.
    events.SetExpectedSlots({13, 14, 15, light_slot});

    // L-FEM vs Q-FEM offsets (observed in pGRAMS_bin_441_0.dat).
    //   event_number : fixed offset (L = Q - 1, no jitter)
    //   event_frame# : fixed offset (L = Q + 1, no jitter)
    // SetLightEventFrameOffsetRange(lo, hi) is also available if a future
    // run needs to tolerate L_event_frame# landing anywhere inside the
    // Q-FEM readout window.
    events.SetLightEventNumberOffset(-1);
    events.SetLightEventFrameOffset(+1);

    // trig_sample# circular-distance tolerance (in 2 MHz samples).
    //   0   -> strict equality (default; current pGRAMS hardware shows
    //          bit-exact L vs Q for every non-stuck event)
    //   4   -> ~±2 us, useful if a future setup has measurable per-FEM
    //          trigger-input latency
    constexpr uint32_t kTrigSampleTolerance = 0;
    events.SetTrigSampleTolerance(kTrigSampleTolerance);

    // false (default): run all L-vs-Q FEM-header comparisons. This
    // exposes the known L-FEM "stuck-event" anomaly in light-trigger
    // runs (~14% of events in pGRAMS_bin_441_0.dat). Set to true to
    // restrict to Q-FEM internal consistency only -- useful for
    // monitoring clean Q-FEM behaviour without L-FEM noise.
    events.SetCompareQFemsOnly(false);

    events.OpenFile(filename);

    // Sweep the requested number of events, count how many trip each error
    // bit, and print a per-bit summary at the end. Also dump details for
    // the first few failing events so we can see what is mismatching.
    std::array<size_t, 32> bit_counts{};
    size_t n_processed = 0;
    size_t n_with_errors = 0;
    size_t n_dumped = 0;
    constexpr size_t max_dump = 5;
    for (size_t evt = 0; evt < num_events; evt++) {
        if (!events.GetEvent()) break;
        n_processed++;
        const uint32_t err = events.getErrorBitword();
        if (err == 0) continue;
        n_with_errors++;
        for (uint32_t bit = 0; bit < 32; bit++) {
            if (err & (1u << bit)) bit_counts[bit]++;
        }
        if (n_dumped < max_dump) {
            auto &es = events.GetEventStruct();
            std::cout << "--- evt " << evt
                      << " err_bitword=0x" << std::hex << err << std::dec << " ---\n";
            std::cout << "  slot          : ";
            for (auto v : es.slot_number) std::cout << v << " ";
            std::cout << "\n  event_number  : ";
            for (auto v : es.event_number) std::cout << v << " ";
            std::cout << "\n  event_frame#  : ";
            for (auto v : es.event_frame_number) std::cout << v << " ";
            std::cout << "\n  trig_frame#   : ";
            for (auto v : es.trigger_frame_number) std::cout << v << " ";
            std::cout << "\n  trig_sample   : ";
            for (auto v : es.trigger_sample) std::cout << v << " ";
            std::cout << std::endl;
            n_dumped++;
        }
    }

    std::cout << "Processed " << n_processed << " events, "
              << n_with_errors << " had errors.\n";
    std::cout << "Per-bit counts (bit -> count):\n";
    for (uint32_t bit = 0; bit < 32; bit++) {
        if (bit_counts[bit] == 0) continue;
        std::cout << "  bit " << (bit + 1) << " : " << bit_counts[bit] << "\n";
    }

    return 0;
}
