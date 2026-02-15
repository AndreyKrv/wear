/*
 * ppg_process.h
 *
 */

#ifndef PPG_PROCESS_H
#define PPG_PROCESS_H

#include "arm_math.h"
#include "stm32g4xx_hal.h"

#define CMD_DELAY	5		// basic delay for most of the commands
#define PPG_FS 		100     // PPG - 100 Hz
/* -------------------------------------------------------------------------- */
/*  PPG Sample data structure                                                           */
/* -------------------------------------------------------------------------- */

typedef struct {
    uint32_t ir;   			// raw IR PPG (24-bit)
    uint16_t hr;      		// heart rate (bpm)
    uint8_t hr_confidence;  // heart rate confidence
    uint16_t spo2;	   		// oxygen saturation (%)
} ppg_sample;

/* -------------------------------------------------------------------------- */
/*  Low-level MAX32664 I²C helpers        */
/* -------------------------------------------------------------------------- */

/**
 * @brief Write a single-byte command to MAX32664.
 *
 * Packet format:
 *   [FAMILY] [INDEX] [VALUE]
 *
 * After the write, the MAX32664 returns a single STATUS byte.
 *
 * @param delay_ms Delay between TX and RX phases (sensor processing time).
 * @return STATUS byte (0x00 = OK)
 */
uint8_t max_write_byte(uint8_t family, uint8_t index, uint8_t value,  uint16_t delay_ms);

/**
 * @brief Read a single byte from MAX32664.
 *
 * Packet format:
 *   TX: [FAMILY] [INDEX]
 *   RX: [STATUS] [VALUE]
 *
 * @param value Pointer to store the returned VALUE byte.
 * @param delay_ms Delay between TX and RX phases (sensor processing time).
 * @return STATUS byte (0x00 = OK)
 */
uint8_t max_read_byte(uint8_t family, uint8_t index, uint8_t *value,  uint16_t delay_ms);

/**
 * @brief Read multiple bytes from MAX32664.
 *
 * Packet format:
 *   TX: [FAMILY] [INDEX]
 *   RX: [STATUS] [BYTE0 ... BYTE(N-1)]
 *
 * @param buffer Output buffer for the data bytes.
 * @param len    Number of bytes to read (excluding STATUS).
 * @param delay_ms Delay between TX and RX phases (sensor processing time).
 * @return STATUS byte (0x00 = OK)
 */
uint8_t max_read_multi(uint8_t family, uint8_t index, uint8_t *buffer, uint8_t len,  uint16_t delay_ms);

/**
 * @brief Read one byte from MAX32664 after sending an extra write parameter.
 *
 * Packet format:
 *   TX: [FAMILY] [INDEX] [WRITE_PARAM]
 *   RX: [STATUS] [VALUE]
 *
 * This command is used for registers that require an additional
 * "write" argument before returning a value (e.g., algorithm settings).
 *
 * @param family   Command family byte.
 * @param index    Command index byte.
 * @param write    Additional parameter required by this command.
 * @param value    Output pointer where the returned byte will be stored.
 * @param delay_ms Delay between TX and RX phases (sensor processing time).
 *
 * @return STATUS byte (0x00 = OK, 0xFF = I2C error)
 */
uint8_t max_read_byte_with_write(uint8_t family, uint8_t index, uint8_t write, uint8_t *value,  uint16_t delay_ms);

/* -------------------------------------------------------------------------- */
/*  High-level MAX32664 interface                                             */
/* -------------------------------------------------------------------------- */

/**
 * @brief Initialize the MAX32664A PPG subsystem.
 *
 * Performs:
 * - MFIO/RSTN hardware reset
 * - Enter Application Mode
 * - ReadDeviceMode() check
 */
HAL_StatusTypeDef ppg_init(I2C_HandleTypeDef *hi2c);

/**
 * @brief Configure the MAX32664A PPG subsystem to work in "Sensor + Algorithm" mode.
 *
 * Performs:
 * - Configure output mode
 * - Enable AGC
 * - Enable AFE (MAX30101)
 * - Enable HR/SpO2 algorithm
 */
HAL_StatusTypeDef ppg_config(void);

/**
 * @brief Read all available PPG samples from the MAX32664 FIFO.
 *
 * Uses:
 *   ReadNumberAvailableSamples → family 0x12, index 0x00
 *   ReadOutputFIFO             → family 0x12, index 0x01
 *
 * @return Number of samples read (0 if none)
 */
int get_PPG_data(ppg_sample *buffer);

int HR_conf_spO2_sample(ppg_sample *sample, ppg_sample *samples, uint16_t length);

/* -------------------------------------------------------------------------- */
/*  Filtering utilities                                                       */
/* -------------------------------------------------------------------------- */

void get_ir(ppg_sample *input, uint32_t *output, uint32_t length);
float32_t ppg_preprocess_sample(uint32_t ir_raw);
void ppg_preprocess_buffer(uint32_t *ppg_raw, float32_t *ppg_out, uint16_t length);
void ppg_filter_init(void);
void filter(float32_t *input, float32_t *output, uint32_t length);
void convert_uint32_to_float(const uint32_t *input, float32_t *output, uint16_t length);


/* -------------------------------------------------------------------------- */
/*  Display utilities                                                         */
/* -------------------------------------------------------------------------- */
uint8_t map_ppg_to_y(float32_t sample);
void add_ppg_samples(float32_t *samples, uint16_t length);
void show_HR_conf_spO2(char *pDst, ppg_sample *samples, uint16_t length);



void resample_ppg(float *ppg_out, uint16_t ecg_len);

#endif /* PPG_PROCESS_H */

