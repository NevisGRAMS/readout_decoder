import decoder_bindings
import pandas as pd
import numpy as np

process = decoder_bindings.ProcessEvents(light_slot=16, use_charge_roi=False, channel_threshold=[], skip_beam_roi = False)
error = decoder_bindings.EventErrorBit

def get_error_bit(error_bits):
    return np.uint32(error_bits.value)

def extract_error(error_type : np.uint32, readout_df : pd.DataFrame):
    error_type = error_type - 1
    mask = np.uint32(1) << error_type
    error_df = readout_df['error_bitword']
    return ((error_df & mask) >> error_type)

test_file = "/Users/josephmezzetti/Documents/GRAMS/readout_data/pGRAMS_bin_106_0.dat"

adc_count_mismatch = get_error_bit(error.adc_count_mismatch)
bad_header_tag = get_error_bit(error.bad_header_tag)
checksum_mismatch = get_error_bit(error.checksum_mismatch)
dma_timeout = get_error_bit(error.dma_timeout)
event_frame_mismatch = get_error_bit(error.event_frame_mismatch)
event_number_gap = get_error_bit(error.event_number_gap)
event_number_mismatch = get_error_bit(error.event_number_mismatch)
fem_status_warning = get_error_bit(error.fem_status_warning)
missing_channels = get_error_bit(error.missing_channels)
missing_fem = get_error_bit(error.missing_fem)
trig_frame_mismatch = get_error_bit(error.trig_frame_mismatch)
trig_sample_mismatch = get_error_bit(error.trig_sample_mismatch)
wrong_slot = get_error_bit(error.wrong_slot)

process.open_file(test_file)

readout_data = []

while process.get_event():
    try:
        tmp_dict = process.get_event_dict()
        readout_data.append(tmp_dict)
        event_num += 1
    except:
        continue