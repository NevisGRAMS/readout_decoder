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

    // Configure the slot numbers that every event is expected to contain.
    // TODO: confirm the 3 Q-FEM slot numbers from the run configuration;
    // the values below match what we observed in the first FEM header of
    // pGRAMS_bin_441_0.dat (slot 13). Update once verified.
    events.SetExpectedSlots({13, 14, 15, light_slot});

    // L-FEM offsets relative to the Q-FEMs (observed in pGRAMS_bin_441_0.dat):
    //   L_event_number = Q_event_number - 1
    //   L_event_frame# = Q_event_frame# + 1
    // Set both to 0 if the hardware is reconfigured so the L-FEM ticks in
    // lockstep with the Q-FEMs.
    events.SetLightEventNumberOffset(-1);
    events.SetLightEventFrameOffset(+1);

    // Skip all L-vs-Q FEM-header comparisons; only the Q-FEMs are
    // checked against each other for the event_number, event_frame#,
    // trig_frame# and trig_sample# fields. Temporary while we
    // investigate the observed L-FEM oddities (timing drift around
    // frame boundaries, occasional "L lags by one event" anomaly); the
    // L-vs-Q comparison code is preserved and will be re-enabled by
    // setting this flag back to false.
    events.SetCompareQFemsOnly(true);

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
