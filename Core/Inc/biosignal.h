/*
 * biosignal.h
 *
 *  Author: Group 01
 */

#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "arm_math.h"

#ifndef _BIOSIGNAL_H_
#define _BIOSIGNAL_H_

#define TX_QUEUE_LEN 10 	// number of packages that can be queued
#define TX_BUF_SIZE  512

typedef struct {
    uint16_t len;
    uint8_t  data[TX_BUF_SIZE];
} TxPacket;

extern float ppg_stream[];
extern uint16_t ppg_write_idx;
extern uint16_t ppg_read_idx;


HAL_StatusTypeDef Biosignal_Init_DMA(ADC_HandleTypeDef *hadc, TIM_HandleTypeDef *htim,
		uint32_t *data_out, uint8_t valueNum);
HAL_StatusTypeDef Print_Init(UART_HandleTypeDef *huart);
void ReadBiosignal_DMA(uint16_t *adc_out, uint16_t *adc_saved, uint8_t valueNum);
void SendData_DMA_fast (float *data, uint32_t valueNum);
void SendData_DMA(float *data, const char *label, uint32_t valueNum);
void SendData2_DMA(float *data1, const char *label1,
		float *data2, const char *label2, uint32_t valueNum);
void sendFloatDataWindow_DMA(const char *label, float32_t *value, uint16_t valueNum);
void PrintText(const char *text);
void PrintText_DMA(const char *text);
void UART_QueueSend(const uint8_t *data, uint16_t len);
void print_signals(float *ecg_buf, float *ppg_buf, uint16_t length);
void UART_StartNext(void);

#endif /* _BIOSIGNAL_H_ */
