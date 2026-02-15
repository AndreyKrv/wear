/*
 * ecg_process.c
 *
 *  Author: Group 01
 */

#include "ecg_process.h"
#include "arm_math.h"
#include <string.h>

// Heart rate calculation parameters
#define THRESHOLD_PEAKS   0.75f    // Adjustable treshold for peak rejection
#define MIN_VALID_BPM     40.0f   // Minimum valid heart rate
#define MAX_VALID_BPM     200.0f  // Maximum valid heart rate
#define OUTLIER_THRESHOLD 0.25f   // 25% deviation threshold for outlier rejection

// ARM CMSIS-DSP Biquad IIR Filter Coefficients (DF2T)
// 8th-order Butterworth Bandpass Filter
// 4 Biquad Stages (Direct Form II Transposed)

#define IIR_NUM_STAGES 4

static float32_t iirState[IIR_NUM_STAGES * 2] = {0};

static float32_t iirCoeff[IIR_NUM_STAGES * 5] =
{
    0.1985410f, 0.3970821f, 0.1985410f, 0.3968774f, -0.2100948f,
    1.0000000f, -2.0000000f, 1.0000000f, 1.9556207f, -0.9566278f,
    0.9780305f, -0.0000000f, 0.9780305f, 0.0219722f, -0.9780305f,
    1.0000000f, -0.0000000f, 1.0000000f, -0.0219722f, -0.9780305f
};

static arm_biquad_cascade_df2T_instance_f32 iirFilterInstance;

void ecg_init(void)
{
    // Clear state buffer
    memset(iirState, 0, sizeof(iirState));

    // Initialize IIR filter
    arm_biquad_cascade_df2T_init_f32(
        &iirFilterInstance,
        IIR_NUM_STAGES,
        iirCoeff,
        iirState
    );
}

void ecg_filter(const float32_t *input, float32_t *output, uint32_t length)
{
    arm_biquad_cascade_df2T_f32(
        &iirFilterInstance,
        input,
        output,
        length
    );
}

void ecg_find_peaks(const float32_t *buffer, uint16_t length, uint16_t *peaks, uint8_t *num_peaks, uint16_t max_peaks)
{
    float32_t max_value, min_value, threshold;
    uint32_t max_index, min_index;
    uint8_t count = 0;

    if (length < 3) {
        *num_peaks = 0;
        return;
    }

    arm_max_f32(buffer, length, &max_value, &max_index);
    arm_min_f32(buffer, length, &min_value, &min_index);

    threshold = THRESHOLD_PEAKS * (max_value - min_value) + min_value;

    for (uint16_t i = 1; i < length - 1; i++) {
        if ((buffer[i] > threshold) &&
            (buffer[i] > buffer[i - 1]) &&
            (buffer[i] > buffer[i + 1])) {
            if (count < max_peaks - 1) {
                peaks[count++] = i;
            }
            else {
                break;
            }
        }
    }

    *num_peaks = count;
}

void ecg_convert_uint16_to_float(const uint16_t *input, float32_t *output, uint16_t length)
{
    for (uint16_t i = 0; i < length; i++) {
        output[i] = (float32_t)input[i];
    }
}

float32_t ecg_calculate_heart_rate(const uint16_t *peaks, uint8_t num_peaks, float32_t sampling_rate)
{
    if (peaks == NULL || num_peaks < 2 || sampling_rate <= 0.0f) {
        return 0.0f;
    }

    /* Precompute valid interval limits in SAMPLES */
    uint32_t min_interval_samples =
        (uint32_t)((60.0f * sampling_rate) / MAX_VALID_BPM);

    uint32_t max_interval_samples =
        (uint32_t)((60.0f * sampling_rate) / MIN_VALID_BPM);

    uint32_t total_interval_samples = 0;
    uint16_t valid_intervals = 0;

    for (uint8_t i = 1; i < num_peaks; i++) {

        uint32_t interval_samples =
            (uint32_t)(peaks[i] - peaks[i - 1]);

        /* Reject outliers using integer comparison */
        if (interval_samples >= min_interval_samples &&
            interval_samples <= max_interval_samples) {

            total_interval_samples += interval_samples;
            valid_intervals++;
        }
    }

    if (valid_intervals == 0) {
        return 0.0f;
    }

    /* Compute BPM from average interval */
    float32_t avg_interval_samples =
        (float32_t)total_interval_samples / (float32_t)valid_intervals;

    return (60.0f * sampling_rate) / avg_interval_samples;
}
