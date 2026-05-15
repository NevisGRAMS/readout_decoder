#include <iostream>
#include "src/process_events.h"
// #include <pybind11/embed.h>

int main() {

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

    // const std::string filename = "/Users/jonsensenig/work/grams/daq_ana/jon_test/pGRAMS_bin_992.dat";
    // const std::string filename = "/home/pgrams/data/nov2025_integration_data/pGRAMS_bin_435_0.dat";
    //const std::string filename = "/home/pgrams/data/sabertooth2_data/data/readout_data/pGRAMS_bin_196_0.dat";
    const std::string filename = "/home/pgrams/data_for_yinrui/pGRAMS_bin_441_0.dat";
    events.OpenFile(filename);
    //events.GetNumEvents(5);
    // Diagnostic dump for the first few events: show every per-FEM header
    // value so we can see exactly which field disagrees across FEMs.
    for (size_t evt = 0; evt < 3; evt++) {
        if (!events.GetEvent()) break;
        auto &es = events.GetEventStruct();
        std::cout << "--- evt " << evt
                  << " err_bitword=0x" << std::hex << events.getErrorBitword()
                  << std::dec << " ---\n";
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
    }

    // for (size_t i = 0; i < 10; i++) { std::cout << i << " "; events.GetEvent(); }

    return 0;
}
