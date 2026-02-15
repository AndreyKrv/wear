/*
 * biosignal.c
 *
 *  Author: Group 01
 */

#include "biosignal.h"
#include "adc.h"
#include "usart.h"
#include "string.h"
#include "stdio.h"
#include "arm_math.h"

#define MSG_BUFFER_SIZE 512

static ADC_HandleTypeDef *adc_handle = NULL;
static UART_HandleTypeDef *uart_handle = NULL;

char msg[5000];  // Global buffers used by send_data functions in DMA mode.
char float_msg[5000];	// DMA transfers require buffers with a stable memory address.

volatile uint8_t tx_busy = 0;
TxPacket tx_queue[TX_QUEUE_LEN];
volatile uint8_t tx_head = 0;
volatile uint8_t tx_tail = 0;



HAL_StatusTypeDef Biosignal_Init_DMA(ADC_HandleTypeDef *hadc, TIM_HandleTypeDef *htim, uint32_t *adc_out, uint8_t valueNum)
{

	// TO USE THIS FUNCTION THE USER MUST:
	// 	-Configure a Timer with Update Events frequency equal to the sampling frequency.
	// 	-Enable the TRGO.
	// 	-Configure an ADC with a DMA Channel.
	// 	-Disable the Continuous Mode.
	// 	-Enable the DMA Continue Requests.
	// 	-Enable the timer trigger.

    if (hadc == NULL || htim == NULL || adc_out == NULL)
        return HAL_ERROR;

    adc_handle = hadc;

    // Start ADC in DMA mode
    HAL_StatusTypeDef status = HAL_ADC_Start_DMA(adc_handle, adc_out, valueNum);
    if (status != HAL_OK)
        return status;

    // Start timer trigger
    status = HAL_TIM_Base_Start(htim);
    if (status != HAL_OK)
        return status;

    return HAL_OK;
}

HAL_StatusTypeDef Print_Init(UART_HandleTypeDef *huart)
{
    if(huart == NULL) return HAL_ERROR;
    uart_handle = huart;
    return HAL_OK;
}

void ReadBiosignal_DMA(uint16_t *adc_out, uint16_t *adc_saved, uint8_t valueNum)
{
	// Copies the current ADC values from the DMA buffer to a separate buffer
	// to prevent them from being overwritten during subsequent DMA transfers.
    memcpy(adc_saved, adc_out, sizeof(uint16_t) * valueNum);

}

static inline uint16_t int_to_str(char *buf, int32_t v)
{
    char tmp[12];
    uint16_t len = 0;

    if (v < 0) {
        buf[len++] = '-';
        v = -v;
    }

    uint8_t i = 0;
    do {
        tmp[i++] = (v % 10) + '0';
        v /= 10;
    } while (v);

    while (i--)
        buf[len++] = tmp[i];

    buf[len++] = '\n';
    return len;
}

void SendData_DMA_fast(float *data, uint32_t valueNum)
{
    static char msg[MSG_BUFFER_SIZE];
    uint16_t offset = 0;
    const float scale = 100.0f;

    for (uint32_t i = 0; i < valueNum; i++) {
        if (offset >= MSG_BUFFER_SIZE - 16)
            break;

        int32_t v = (int32_t)(data[i] * scale);
        offset += int_to_str(msg + offset, v);
    }

    HAL_UART_Transmit_DMA(uart_handle, (uint8_t*)msg, offset);
}

void SendData_DMA (float *data, const char *label, uint32_t valueNum)
{

    static char msg[MSG_BUFFER_SIZE];
    uint16_t offset = 0;

    if(uart_handle == NULL || data == NULL || label == NULL)
        return;


    for(uint32_t i = 0; i < valueNum; i++) {

        int n = snprintf(msg + offset, MSG_BUFFER_SIZE - offset, "%s: %.2f\r\n", label, data[i]);
        if(n < 0 || n >= MSG_BUFFER_SIZE - offset) break;
        offset += n;

    }

    HAL_UART_Transmit_DMA(uart_handle, (uint8_t*)msg, offset);

}

void SendData2_DMA(float *data1, const char *label1,
		float *data2, const char *label2, uint32_t valueNum)
{

    static char msg[2*MSG_BUFFER_SIZE];
    uint16_t offset = 0;

    for(uint32_t i = 0; i < valueNum; i++) {

        int n = snprintf(msg + offset, 2*MSG_BUFFER_SIZE - offset, "%s:%.2f, %s:%.2f\r\n", label1, data1[i], label2, data2[i]);
        if(n < 0 || n >= 2*MSG_BUFFER_SIZE - offset) break;
        offset += n;

    }

    HAL_UART_Transmit_DMA(uart_handle, (uint8_t*)msg, offset);

}

void sendFloatDataWindow_DMA(const char *label, float32_t *value, uint16_t valueNum)
{
    if (uart_handle == NULL) return;

    // 1) Svuota il buffer prima di usarlo
    memset(float_msg, 0, sizeof(float_msg));

    uint16_t offset = 0;

    // 2) Scrivi i valori nel buffer
    for (uint16_t i = 0; i < valueNum; i++)
    {
        if (label != NULL)
            offset += sprintf(&float_msg[offset], "%s: %f\r\n", label, value[i]);
        else
            offset += sprintf(&float_msg[offset], "%f\r\n", value[i]);
    }

    // 3) Trasmetti SOLO ciò che hai scritto
    HAL_UART_Transmit_DMA(uart_handle, (uint8_t*)float_msg, offset);
}

void PrintText(const char *text)
{
    if(uart_handle == NULL || text == NULL) return;
    HAL_UART_Transmit(uart_handle, (uint8_t*)text, strlen(text), HAL_MAX_DELAY);
}


void PrintText_DMA(const char *text)
{
    if(uart_handle == NULL || text == NULL) return;
    HAL_UART_Transmit_DMA(uart_handle, (uint8_t*)text, strlen(text));
}

void UART_QueueSend(const uint8_t *data, uint16_t len)
{
    uint8_t next = (tx_head + 1) % TX_QUEUE_LEN;
    if (next == tx_tail)
        return; // queue full

    memcpy(tx_queue[tx_head].data, data, len);
    tx_queue[tx_head].len = len;
    tx_head = next;

    if (!tx_busy)
        UART_StartNext();
}

void print_signals(float *ecg_buf, float *ppg_buf, uint16_t length)
{
    if (uart_handle == NULL) return;

    static uint8_t msg[TX_BUF_SIZE];
    uint16_t offset = 0;

    for (uint16_t i = 0; i < length; i++)
    {
        int ppg_index = i / 2;  // 2:1 ratio ECG:PPG

        offset += snprintf((char*)&msg[offset],
                           TX_BUF_SIZE - offset,
                           "ECG: %.4f, PPG: %.4f\r\n",
                           ecg_buf[i],
                           ppg_buf[ppg_index]);
    }

    UART_QueueSend(msg, offset);
}


void UART_StartNext(void)
{
    if (tx_tail == tx_head)
        return; // queue is empty

    tx_busy = 1;
    HAL_UART_Transmit_DMA(
        &huart2,
        tx_queue[tx_tail].data,
        tx_queue[tx_tail].len
    );
}


void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        tx_tail = (tx_tail + 1) % TX_QUEUE_LEN;
        tx_busy = 0;
        UART_StartNext();
    }
}
