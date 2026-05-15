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
    for (size_t evt = 0; evt < 3; evt++) {
        events.GetEvent(); // fills the event struct with an event from event start to event end markers (returns False when the last event is reached)
        auto evt_struct = events.GetEventStruct();

        // access the EventStruct members, print etc. e.g. to print the FEMs in the event
        for (auto &slot : evt_struct.slot_number) std::cout << slot << ", ";
        std::cout << " | err_bitword=0x" << std::hex << events.getErrorBitword() << std::dec;
        std::cout << std::endl;

     }

    // for (size_t i = 0; i < 10; i++) { std::cout << i << " "; events.GetEvent(); }

    return 0;
}
