/*
 * motion_process.h
 *
 * Created on: Jan 21, 2026
 * Author: airan
 */

#ifndef MOTION_PROCESS_H
#define MOTION_PROCESS_H

#include "arm_math.h"

// Step Counting Threshold
#define STEP_THRESHOLD         0.14f

// Minimum samples between steps to avoid double counting
#define DEBOUNCE_SAMPLES       50

// Posture Thresholds (Absolute Y-axis value)
#define POSTURE_THRESHOLD_Y    0.7f    // Above 0.7g -> Standing
#define POSTURE_LYING_MAX      0.3f    // Below 0.3g -> Lying down

// Posture States
#define POSTURE_STANDING       0
#define POSTURE_LYING          1


/**
 * @brief Initialize Motion processing internal variables and filters
 * Call this function once at system startup.
 */
void motion_process_init(void);

/**
 * @brief Calculate Magnitude vector from 3-axis data
 * Uses efficient hardware sqrt instruction.
 * @param input_X Input buffer X axis
 * @param input_Y Input buffer Y axis
 * @param input_Z Input buffer Z axis
 * @param output_Mag Output buffer for Magnitude values
 * @param length Buffer length
 */
void calculate_magnitude(const float32_t *input_X, const float32_t *input_Y, const float32_t *input_Z, float32_t *output_Mag, uint32_t length);

/**
 * @brief Apply FIR Band-Pass Filter (Python Designed)
 * Removes Gravity (DC) and High Freq Noise using CMSIS-DSP.
 * @param raw_signal Input buffer (Raw Magnitude with Gravity)
 * @param filtered_signal Output buffer (Filtered Magnitude, Centered at 0.0)
 * @param length Buffer length
 */
void motion_filter(float32_t *raw_signal, float32_t *filtered_signal, uint32_t length);

/**
 * @brief Detect Posture based on Y-axis average orientation
 * WARNING: Requires RAW data (containing Gravity). Do not use filtered data!
 * @param input_Y Input buffer Y axis
 * @param length Buffer length
 * @return Detected Posture State
 */
uint8_t detect_posture(const float32_t *input_Y, uint32_t length);

/**
 * @brief Count steps in the signal based on Threshold Logic
 * WARNING: Expects BAND-PASS filtered data (centered at 0.0g, no Gravity)
 * @param input_Mag Input buffer (Filtered Magnitude)
 * @param length Buffer length
 * @return Number of steps detected in this buffer
 */
uint16_t count_steps(const float32_t *input_Mag, uint32_t length);

#endif /* MOTION_PROCESS_H */
