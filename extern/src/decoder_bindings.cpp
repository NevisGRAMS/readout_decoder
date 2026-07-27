//
// Created by Jon Sensenig on 3/14/25.
//

#include "process_events.h"
#include "process_events_py.h"
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>


namespace py = pybind11;

py::array_t<uint16_t> ExtReconstructLightWaveforms(uint16_t channel, py::array_t<uint16_t> &channels, double min_frame_number,
    py::array_t<double> &samples, py::array_t<double> &frames, py::array_t<uint16_t> &adc_words, uint16_t time_size) {

    constexpr int samples_per_frame = 255 * 32; // timesize * 32MHz
    std::array<uint16_t, 4 * samples_per_frame> channel_full_waveform{};

    for (auto &sample : channel_full_waveform) { sample = 2048; }

    //######################
    // Get buffer info
    const py::buffer_info buf_ch = channels.request();
    const py::buffer_info buf_sample = samples.request();
    const py::buffer_info buf_frame = frames.request();
    const py::buffer_info buf_adc_word = adc_words.request();

    // Access data
    auto* channel_ptr = static_cast<uint16_t*>(buf_ch.ptr);
    auto* sample_ptr = static_cast<double*>(buf_sample.ptr);
    auto* frame_ptr = static_cast<double*>(buf_frame.ptr);
    auto* adc_word_ptr = static_cast<uint16_t*>(buf_adc_word.ptr);
    //########################

    //const auto min_it = std::min_element(frame_ptr, frame_ptr + buf_frame.size);
    //double min_frame_number = min_it != (frame_ptr + buf_frame.size) ? *min_it : 0;

    for (size_t roi = 0; roi < buf_ch.size; roi++) {
        if (channel_ptr[roi] != channel) continue;
        size_t frame_offset = (frame_ptr[roi] - min_frame_number) * samples_per_frame;
        size_t start_idx = sample_ptr[roi] + frame_offset;
        size_t end_idx = std::min((start_idx + buf_adc_word.shape[1]), channel_full_waveform.size());
        for (size_t idx = start_idx; idx < end_idx; idx++) {
            channel_full_waveform.at(idx) = adc_word_ptr[(roi*buf_adc_word.shape[1]) + (idx - start_idx)];
        }
    }
    return to_numpy_array_1d(channel_full_waveform);
}

py::array_t<double> ExtReconstructLightAxis(double trig_frame, double trig_sample_clk64,
    double min_frame_number, double time_size, bool relative_to_trigger) {

    constexpr double samples_per_frame = 255 * 32; // timesize * 32MHz (64MHz clock ticks)
    constexpr double light_sample_interval = 15.625;

    //######################
    // Get buffer info
    //const py::buffer_info buf_frame = frames.request();
    //auto* frame_ptr = static_cast<double*>(buf_frame.ptr);

    //const auto min_it = std::min_element(frame_ptr, frame_ptr + buf_frame.size);
    // double min_frame_number = min_it != (frame_ptr + buf_frame.size) ? *min_it : 0;

    //const double frame_offset = (trig_frame - min_frame_number) * light_sample_interval;
    double trigger_index = 0;
    if (relative_to_trigger) {
        const double frame_offset = (trig_frame - min_frame_number) * samples_per_frame; // frame(s) to 64MHz clock ticks
        trigger_index = frame_offset + trig_sample_clk64; // in 64MHz clock ticks
    }

    std::array<double, 4 * static_cast<size_t>(samples_per_frame)> light_axis{};
    double tick_idx = 0;
    for (auto &tick : light_axis) {
        tick = (tick_idx - trigger_index) * light_sample_interval;
        tick_idx++;
    }
    return py::array_t(light_axis.size(), &light_axis[0]);
}

PYBIND11_MODULE(decoder_bindings, m) {
    pybind11::module_ np = pybind11::module_::import("numpy");
    
    py::class_<ProcessEvents>(m, "ProcessEvents")
        // Constructor
        .def(py::init<const uint16_t, bool, const std::vector<uint16_t>, bool>(),
           py::arg("light_slot"), py::arg("use_charge_roi"), py::arg("channel_threshold"), py::arg("skip_beam_roi"))
        .def("open_file", &ProcessEvents::OpenFile, py::arg("filename"))
        .def("get_event", &ProcessEvents::GetEvent)
        .def("get_num_events", &ProcessEvents::GetNumEvents, py::arg("num_events"))
        .def("charge_roi", &ProcessEvents::ChargeRoi)
        .def("get_event_dict", &ProcessEvents::GetEventDict);

    m.def("get_full_light_waveform", &ExtReconstructLightWaveforms);
    m.def("get_full_light_axis", &ExtReconstructLightAxis);

    pybind11::enum_<ProcessEvents::EventErrorBit>(m, "EventErrorBit", pybind11::arithmetic())
        .value("missing_fem", ProcessEvents::EventErrorBit::missing_fem)
        .value("wrong_slot", ProcessEvents::EventErrorBit::wrong_slot)
        .value("event_number_mismatch", ProcessEvents::EventErrorBit::event_number_mismatch)
        .value("event_frame_mismatch", ProcessEvents::EventErrorBit::event_frame_mismatch)
        .value("trig_frame_mismatch", ProcessEvents::EventErrorBit::trig_frame_mismatch)
        .value("trig_sample_mismatch", ProcessEvents::EventErrorBit::trig_sample_mismatch)
        .value("missing_channels", ProcessEvents::EventErrorBit::missing_channels)
        .value("adc_count_mismatch", ProcessEvents::EventErrorBit::adc_count_mismatch)
        .value("fem_status_warning", ProcessEvents::EventErrorBit::fem_status_warning)
        .value("event_number_gap", ProcessEvents::EventErrorBit::event_number_gap)
        .value("bad_header_tag", ProcessEvents::EventErrorBit::bad_header_tag)
        .value("checksum_mismatch", ProcessEvents::EventErrorBit::checksum_mismatch)
        .value("dma_timeout", ProcessEvents::EventErrorBit::dma_timeout)
        .export_values(); // Allows accessing values directly if needed

    
}
