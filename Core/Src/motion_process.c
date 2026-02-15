/*
 * motion_process.c
 *
 * Created on: Jan 21, 2026
 * Author: airan
 */

#include "motion_process.h"
#include "arm_math.h"
#include <string.h>
#include <math.h>
#include "main.h"

// IIR Filter settings: 4th order Butterworth (Band-pass 0.5Hz - 20Hz)
#define IIR_NUM_STAGES      4

static arm_biquad_cascade_df2T_instance_f32 iirFilterInstance;
static float32_t iirState[IIR_NUM_STAGES * 2] = {0};

// Biquad Coefficients (b0, b1, b2, a1, a2)
static float32_t iirCoeff[IIR_NUM_STAGES * 5] = {
    0.00442538f, 0.00885075f, 0.00442538f, 1.08284818f, -0.31547012f,
    1.00000000f, 2.00000000f, 1.00000000f, 1.33595339f, -0.64674401f,
    1.00000000f, -2.00000000f, 1.00000000f, 1.97014347f, -0.97040805f,
    1.00000000f, -2.00000000f, 1.00000000f, 1.98821646f, -0.98846501f
};

static uint32_t samples_since_last_step;
static uint32_t laying_confirmed_time;
static uint32_t startup_ignore_timer;


void motion_process_init(void)
{
    samples_since_last_step = DEBOUNCE_SAMPLES;
    startup_ignore_timer = 300;
    laying_confirmed_time=0;

    // Reset filter state to zero
    memset(iirState, 0, sizeof(iirState));

    // Initialize CMSIS-DSP Biquad Filter instance
    arm_biquad_cascade_df2T_init_f32(&iirFilterInstance, IIR_NUM_STAGES, iirCoeff, iirState);
}


void calculate_magnitude(const float32_t *input_X, const float32_t *input_Y, const float32_t *input_Z, float32_t *output_Mag, uint32_t length)
{
    for (uint32_t i = 0; i < length; i++){
        float32_t sum_sq = (input_X[i] * input_X[i]) + (input_Y[i] * input_Y[i]) + (input_Z[i] * input_Z[i]);
        arm_sqrt_f32(sum_sq, &output_Mag[i]);
    }
}


void motion_filter(float32_t *raw_signal, float32_t *filtered_signal, uint32_t length)
{
    arm_biquad_cascade_df2T_f32(&iirFilterInstance, raw_signal, filtered_signal, length);
}


uint8_t detect_posture(const float32_t *input_Y, uint32_t length)
{
    float32_t mean_y;
    arm_mean_f32(input_Y, length, &mean_y);

    float32_t abs_y = fabsf(mean_y);

    // Standing: Gravity is aligned with Y axis
    if (abs_y > POSTURE_THRESHOLD_Y) {
        laying_confirmed_time = 0;
        return POSTURE_STANDING;
    }

    // Lying: Gravity is perpendicular to Y axis
    if (abs_y < POSTURE_LYING_MAX) {
    	if(laying_confirmed_time == 0){
    		laying_confirmed_time = HAL_GetTick();
    	}
        // Confirm lying state only after 5 seconds of stability
    	if((HAL_GetTick() - laying_confirmed_time) >= 5000){
    		return POSTURE_LYING;
    	}
    } else {
    	laying_confirmed_time = 0;
    }
    return POSTURE_STANDING;
}


uint16_t count_steps(const float32_t *input_Mag, uint32_t length)
{
    uint16_t steps_found = 0;

    for (uint32_t i = 1; i < length; i++){
    	// Ignore initial samples to allow filter stabilization
    	if (startup_ignore_timer > 0) {
    		startup_ignore_timer--;
    	    continue;
    	}

    	samples_since_last_step++;

        // Detect upward crossing of the threshold
        if (input_Mag[i] > STEP_THRESHOLD && input_Mag[i-1] <= STEP_THRESHOLD){
            // Check debounce to avoid multiple counts for a single step
            if (samples_since_last_step > DEBOUNCE_SAMPLES){
                steps_found++;
                samples_since_last_step = 0;
            }
        }
    }
    return steps_found;
}
