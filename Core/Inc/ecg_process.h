/*
 * ecg_process.h
 *
 *  Author: Group 01
 */

#ifndef INC_ECG_PROCESS_H_
#define INC_ECG_PROCESS_H_

#include "arm_math.h"

/**
 * @brief Initialize ECGG processing (IIR filter)
 */
void ecg_init(void);

/**
 * @brief Apply IIR bandpass filter
 * @param input Input buffer
 * @param output Output buffer
 * @param length Buffer length
 */
void ecg_filter(const float32_t *input, float32_t *output, uint32_t length);


/**
 * @brief Find peaks in signal
 * @param buffer Input signal buffer
 * @param length Buffer length
 * @param peaks Output array for peak indices
 * @param num_peaks Number of peaks found
 */
void ecg_find_peaks(const float32_t *buffer, uint16_t length, uint16_t *peaks, uint8_t *num_peaks, uint16_t max_peaks);


/**
 * @brief Convert uint16_t ADC values to float32_t
 * @param input Input uint16 buffer
 * @param output Output float buffer
 * @param length Buffer length
 */
void ecg_convert_uint16_to_float(const uint16_t *input, float32_t *output, uint16_t length);

/**
 * @brief Calculate heart rate from detected peaks
 * @param peaks Array of peak indices
 * @param num_peaks Number of detected peaks
 * @param sampling_rate Sampling rate in Hz (e.g., 100.0f)
 * @return Heart rate in BPM (beats per minute), or 0.0f if calculation fails
 */
float32_t ecg_calculate_heart_rate(const uint16_t *peaks, uint8_t num_peaks, float32_t sampling_rate);

#endif /* INC_ECG_PROCESS_H_ */

