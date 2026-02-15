/*
 * ppg_process.c
 *
 *  Created on: Jan 16, 2026
 *      Author: vince
 */

#include "ppg_process.h"
#include "arm_math.h"
#include "i2c.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include "stm32g4xx_hal.h"
#include "biosignal.h"

// ======================================================
//  DEBUG SWITCH
// ======================================================
#define DEBUG_PPG 0   // 1 to reactivate all prints
// ======================================================

// MAX32664 I2C 7-bit address = 0x55
#define MAX32664_ADDR   (0x55 << 1)

// DISPLAY DEFINES
#define GRAPH_HEIGHT 48 // parte alta del display per il grafico
#define TEXT_Y 50 // parte bassa per scrivere testo
#define DISPLAY_UPDATE_MS 50


// 8th-order Butterworth Bandpass Filter
// 4 Biquad Stages (Direct Form II Transposed)

#define IIR_NUM_STAGES 4

static float32_t iirState[IIR_NUM_STAGES * 2] = {0};

static float32_t iirCoeff[IIR_NUM_STAGES * 5] =
{
		0.0033628f, 0.0067256f, 0.0033628f, 1.1951645f, -0.3854020f,
		1.0000000f, 2.0000000f, 1.0000000f, 1.3768390f, -0.6873495f,
		1.0000000f, -2.0000000f, 1.0000000f, 1.8710766f, -0.8763768f,
		1.0000000f, -2.0000000f, 1.0000000f, 1.9557150f, -0.9597437f
};

static arm_biquad_cascade_df2T_instance_f32 iirFilterInstance;

static I2C_HandleTypeDef *i2c_handle = NULL;

// PPG graph
uint8_t x_pos = 0;
uint8_t last_x = 0;
uint8_t last_y = 0;
bool first_point = true;

// --- PPG RESAMPLING BUFFER ---
float ppg_stream[PPG_FS];
uint16_t ppg_write_idx = 0;
uint16_t ppg_read_idx = 0;


/* -------------------------------------------------------------------------- */
/*  Low-level MAX32664 I2C helpers                                            */
/* -------------------------------------------------------------------------- */

uint8_t max_write_byte(uint8_t family, uint8_t index, uint8_t value, uint16_t delay_ms)
{
    uint8_t buf[3] = { family, index, value };

    if (HAL_I2C_Master_Transmit(i2c_handle, MAX32664_ADDR, buf, 3, HAL_MAX_DELAY) != HAL_OK)
        return 0xFF;

    HAL_Delay(delay_ms);
    uint8_t status;
    if (HAL_I2C_Master_Receive(i2c_handle, MAX32664_ADDR, &status, 1, HAL_MAX_DELAY) != HAL_OK)
        return 0xFF;

    return status;
}

uint8_t max_read_byte(uint8_t family, uint8_t index, uint8_t *value, uint16_t delay_ms)
{
    uint8_t cmd[2] = { family, index };

    if (HAL_I2C_Master_Transmit(i2c_handle, MAX32664_ADDR, cmd, 2, HAL_MAX_DELAY) != HAL_OK)
        return 0xFF;

    HAL_Delay(delay_ms);
    uint8_t buf[2];
    if (HAL_I2C_Master_Receive(i2c_handle, MAX32664_ADDR, buf, 2, HAL_MAX_DELAY) != HAL_OK)
        return 0xFF;

    uint8_t status = buf[0];
    *value = buf[1];
    return status;
}

uint8_t max_read_multi(uint8_t family, uint8_t index, uint8_t *buffer, uint8_t len, uint16_t delay_ms)
{
    uint8_t cmd[2] = { family, index };

    if (HAL_I2C_Master_Transmit(i2c_handle, MAX32664_ADDR, cmd, 2, HAL_MAX_DELAY) != HAL_OK)
        return 0xFF;

    HAL_Delay(delay_ms);

    uint8_t tmp[1 + 64];
    if (HAL_I2C_Master_Receive(i2c_handle, MAX32664_ADDR, tmp, len + 1, HAL_MAX_DELAY) != HAL_OK)
        return 0xFF;

    uint8_t status = tmp[0];
    memcpy(buffer, &tmp[1], len);
    return status;
}

uint8_t max_read_multi_fast(uint8_t family, uint8_t index, uint8_t *buffer, uint8_t len)
{
    uint8_t cmd[2] = { family, index };

    // invia comando (family + index)
    if (HAL_I2C_Master_Transmit(i2c_handle, MAX32664_ADDR, cmd, 2, HAL_MAX_DELAY) != HAL_OK)
        return 0xFF;

    // leggi direttamente i dati (status + payload)
    uint8_t tmp[1 + 64];
    if (HAL_I2C_Master_Receive(i2c_handle, MAX32664_ADDR, tmp, len + 1, HAL_MAX_DELAY) != HAL_OK)
        return 0xFF;

    uint8_t status = tmp[0];
    memcpy(buffer, &tmp[1], len);

    return status;
}

uint8_t max_read_byte_with_write(uint8_t family, uint8_t index, uint8_t write, uint8_t *value, uint16_t delay_ms)
{
    uint8_t tx[3] = {family, index, write};
    uint8_t rx[2];

    if (HAL_I2C_Master_Transmit(i2c_handle, MAX32664_ADDR, tx, 3, HAL_MAX_DELAY) != HAL_OK)
        return 0xFF;

    HAL_Delay(delay_ms);

    if (HAL_I2C_Master_Receive(i2c_handle, MAX32664_ADDR, rx, 2, HAL_MAX_DELAY) != HAL_OK)
        return 0xFF;

    *value = rx[1];
    return rx[0];
}


/* -------------------------------------------------------------------------- */

HAL_StatusTypeDef ppg_init(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == NULL)
        return HAL_ERROR;

    i2c_handle = hi2c;

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    char msg[64];

    /* 1) MFIO = OUTPUT HIGH */
    GPIO_InitStruct.Pin = MFIO_Pin_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(MFIO_Pin_GPIO_Port, &GPIO_InitStruct);

    HAL_GPIO_WritePin(MFIO_Pin_GPIO_Port, MFIO_Pin_Pin, GPIO_PIN_SET);

    /* RSTN output */
    GPIO_InitStruct.Pin = RSTN_Pin_Pin;
    HAL_GPIO_Init(RSTN_Pin_GPIO_Port, &GPIO_InitStruct);

    /* 2) Reset hardware */
    HAL_GPIO_WritePin(RSTN_Pin_GPIO_Port, RSTN_Pin_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(RSTN_Pin_GPIO_Port, RSTN_Pin_Pin, GPIO_PIN_SET);

    HAL_Delay(1000);


    /* 3) MFIO = INPUT_PULLUP + EXTI */
    /*
    GPIO_InitStruct.Pin = MFIO_Pin_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(MFIO_Pin_GPIO_Port, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
	*/

    /* 4) ReadDeviceMode */
    uint8_t device_mode = 0;
    uint8_t status = max_read_byte(0x00, 0x00, &device_mode, CMD_DELAY);

#if DEBUG_PPG
    sprintf(msg, "DMOD=%u status=%u\r\n", device_mode, status);
    PrintText(msg);
#endif

    if (status != 0x00 || device_mode != 0x00)
        return HAL_ERROR;

    return ppg_config();
}

HAL_StatusTypeDef ppg_config(void)
{
    char msg[64];
    uint8_t status = 0;

    /* SetOutputMode = sensor + algorithm */
    status = max_write_byte(0x10, 0x00, 0x03, CMD_DELAY);
#if DEBUG_PPG
    sprintf(msg, "CFG1 SetOutputMode=%u\r\n", status);
    PrintText(msg);
#endif
    if (status != 0x00) return HAL_ERROR;
    HAL_Delay(20);

    /* FIFO threshold */
    status = max_write_byte(0x10, 0x01, 0x0F, CMD_DELAY);
#if DEBUG_PPG
    sprintf(msg, "CFG2 FIFOth=%u\r\n", status);
    PrintText(msg);
#endif
    if (status != 0x00) return HAL_ERROR;
    HAL_Delay(20);

    /* Enable AGC */
    status = max_write_byte(0x52, 0x00, 0x0F, 20);
#if DEBUG_PPG
    sprintf(msg, "CFG3 AGC=%u\r\n", status);
    PrintText(msg);
#endif
    if (status != 0x00) return HAL_ERROR;
    HAL_Delay(200);

    /* Enable AFE */
    status = max_write_byte(0x44, 0x03, 0x01, 40);
#if DEBUG_PPG
    sprintf(msg, "CFG4 AFE=%u\r\n", status);
    PrintText(msg);
#endif
    if (status != 0x00) return HAL_ERROR;
    HAL_Delay(60);

    /* Enable Algorithm */
    status = max_write_byte(0x52, 0x02, 0x01, 60);
#if DEBUG_PPG
    sprintf(msg, "CFG5 ALG=%u\r\n", status);
    PrintText(msg);
#endif
    if (status != 0x00) return HAL_ERROR;
    HAL_Delay(60);

    /* Read algorithm sample rate */
    uint8_t algo_samples = 0;
    status = max_read_byte_with_write(0x51, 0x00, 0x03, &algo_samples, CMD_DELAY);

#if DEBUG_PPG
    sprintf(msg, "AlgoSamples=%u status=%u\r\n", algo_samples, status);
    PrintText(msg);
    PrintText("PPG INIT OK\r\n");
#endif

    return HAL_OK;
}

int get_PPG_data(ppg_sample *buffer)
{
    char msg[64];

    uint8_t n = 0;

    // read how many samples are currently stored in the MAX32664 FIFO
    uint8_t status = max_read_byte(0x12, 0x00, &n, CMD_DELAY);

#if DEBUG_PPG
    sprintf(msg, "[PPG] status=%u", status);
    PrintText(msg);

    sprintf(msg, "[PPG] n=%u", n);
    PrintText(msg);
#endif

    // checks if there was a communication error
    if (status != 0x00)
    {
#if DEBUG_PPG
        PrintText("[PPG] ERROR: status != 0");
#endif
        return 0;
    }

    // no samples available in the FIFO
    if (n == 0)
    {
#if DEBUG_PPG
        PrintText("[PPG] FIFO empty");
#endif
        return 0;
    }

    // five samples max
    if(n > 5)
    	n = 5;

    // read 'n' samples one by one
    for (int i = 0; i < n; i++)
    {
        uint8_t buf[21] = {0};

        // read a 21 byte data block
        status = max_read_multi(0x12, 0x01, buf, 21, CMD_DELAY);

#if DEBUG_PPG
        sprintf(msg, "[PPG] read_multi status=%u", status);
        PrintText(msg);
#endif

        // if reading fails, the processing is stopped
        if (status != 0x00)
        {
#if DEBUG_PPG
            PrintText("[PPG] ERROR: read_multi failed");
#endif
            break;
        }

        // pointer to the output sample
        ppg_sample *s = &buffer[i];

        // rebuild the 24-bit IR value from 3 bytes
        uint32_t ir = ((uint32_t)buf[0] << 16) |
                      ((uint32_t)buf[1] << 8)  |
                      ((uint32_t)buf[2]);

        s->ir = ir;

        // HR is encoded as "HR * 10"
        uint16_t hr10 = ((uint16_t)buf[12] << 8) | buf[13];

        // HR confidence
        uint8_t hr_conf = buf[14];

        // SpO2 is encoded as "SpO2 * 10"
        uint16_t spo210 = ((uint16_t)buf[15] << 8) | buf[16];

        s->hr_confidence = hr_conf;
        s->hr   = hr10 / 10.0f;
        s->spo2 = spo210 / 10.0f;

#if DEBUG_PPG
        sprintf(msg, "[PPG] sample %d IR=%lu HR=%u CONF=%u SPO2=%u",
                i, (unsigned long)ir, s->hr, hr_conf, s->spo2);
        PrintText(msg);
#endif
    }

#if DEBUG_PPG
    sprintf(msg, "[PPG] returning n=%u", n);
    PrintText(msg);
#endif

    // return the number of samples successfully read
    return n;
}

//returns 1 if new data has to be printed, 0 if there is no valid data, 2 if data has not changed since last iteration
int HR_conf_spO2_sample(ppg_sample *sample, ppg_sample *samples, uint16_t length)
{
	ppg_sample *found = NULL;
	for(int i = 0; i<length; i++){
		if(samples[i].hr_confidence > 80){	// pretty good confidence
			found = &samples[i];
		}
	}
	if(found == NULL){
		sample = NULL;
		return 0;
	} else if((found->hr != sample->hr) || (found->hr_confidence != sample->hr_confidence) || (found->spo2 != sample->spo2)) {
		sample = found;
		return 1;
	} else {
		return 2;
	}
}

// Preprocesses a single sample
float32_t ppg_preprocess_sample(uint32_t ir_raw)
{
    static float32_t baseline = 0.0f;

    // DC removal
    baseline = 0.999f * baseline + 0.001f * (float32_t)ir_raw;

    float32_t ir_ac = (float32_t)ir_raw - baseline;

    // normalization
    float32_t ir_norm = ir_ac * 0.00001f;

    return ir_norm;
}

// Preprocesses a buffer of data
void ppg_preprocess_buffer(uint32_t *ppg_raw, float32_t *ppg_out, uint16_t length)
{
    for(uint16_t i = 0; i < length; i++)
    {
        ppg_out[i] = ppg_preprocess_sample(ppg_raw[i]);
    }
}


void convert_uint32_to_float(const uint32_t *input, float32_t *output, uint16_t length)
{
    for (uint16_t i = 0; i < length; i++)
        output[i] = (float32_t)input[i];
}

// Obtains just the IR values from the struct representing the whole PPG sample
void get_ir(ppg_sample *input, uint32_t *output, uint32_t length)
{
    for (uint32_t i = 0; i < length; i++)
        output[i] = input[i].ir;
}

void ppg_filter_init(void)
{
    memset(iirState, 0, sizeof(iirState));

    arm_biquad_cascade_df2T_init_f32(
        &iirFilterInstance,
        IIR_NUM_STAGES,
        iirCoeff,
        iirState
    );
}

void filter(float32_t *input, float32_t *output, uint32_t length)
{
    arm_biquad_cascade_df2T_f32(
        &iirFilterInstance,
        input,
        output,
        length
    );
}

// DISPLAY FUNCTIONS

uint8_t map_ppg_to_y(float32_t sample) {
    const float32_t min = -0.002f;
    const float32_t max = +0.002f;

    // clamp
    if (sample < min) sample = min;
    if (sample > max) sample = max;

    float32_t norm = (sample - min) / (max - min);   // 0 → 1

    // mappa in 0–47
    uint8_t y = (uint8_t)(norm * (GRAPH_HEIGHT - 1));

    // inverti asse Y
    y = GRAPH_HEIGHT - 1 - y;

    return y;
}


void add_ppg_samples(float32_t *samples, uint16_t length) {

    static uint32_t last_update = 0;
    static uint8_t skipped = 0;

    // aggiorna il display solo ogni 50 ms
    if (HAL_GetTick() - last_update < DISPLAY_UPDATE_MS) {
        return;
    }
    last_update = HAL_GetTick();

    // disegna solo un campione ogni 3
    for (uint16_t i = 0; i < length; i++) {

        skipped++;
        if (skipped < 3) continue;
        skipped = 0;

        uint8_t y = map_ppg_to_y(samples[i]);

        if (x_pos == 0) {
            // pulisci SOLO l'area del grafico una volta per frame
            ssd1306_FillRectangle(0, 0, SSD1306_WIDTH - 1, GRAPH_HEIGHT - 1, Black);
            first_point = true;
        }

        if (!first_point) {
            ssd1306_Line(last_x, last_y, x_pos, y, White);
        }

        last_x = x_pos;
        last_y = y;
        first_point = false;

        x_pos++;
        if (x_pos >= SSD1306_WIDTH) {
            x_pos = 0;
        }
    }

    ssd1306_UpdateScreen();
}

/*
void show_HR_conf_spO2(uint16_t HR, uint16_t spO2, uint8_t confidence)
{
	ssd1306_FillRectangle(0, TEXT_Y, SSD1306_WIDTH - 1, SSD1306_HEIGHT - 1, Black);
	ssd1306_SetCursor(0, TEXT_Y);
	sprintf(pDst, "HR=%u - SPO2=%u%%\r\n", found->hr, found->spo2);
	ssd1306_WriteString(pDst, Font_7x10, White);
	ssd1306_UpdateScreen();
}*/




void resample_ppg(float *ppg_out, uint16_t ecg_len)
{
    uint16_t ppg_len = ecg_len / 2;  // 10 ECG → 5 PPG

    for (uint16_t i = 0; i < ppg_len; i++)
    {
        ppg_out[i] = ppg_stream[ppg_read_idx];
        ppg_read_idx = (ppg_read_idx + 1) % PPG_FS;
    }
}

