/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "biosignal.h"
#include "ppg_process.h"
#include "ecg_process.h"
#include "motion_process.h"
#include "stdio.h"
#include "string.h"
#include "arm_math.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define ADC_BUFFER_SIZE 10
#define ELAB_WINDOW_SIZE 1200 // MUST be >= ADC_BUFFER_SIZE

#define MAX_PEAKS 20
#define SAMP_FREQ 200.0f

#define SSD1306_MSG_SIZE 10

// IMU SENSOR
#define LSM9DS1_ADDR       (0x6B << 1) // I2C address (shifted)
#define REG_CTRL_REG6_XL   0x20        // Accelerometer Configuration Register
#define REG_OUT_X_L_XL     0x28        // Data Output Register

#define MOTION_BUF_LEN 50

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

// Flag di stato
volatile uint8_t transmitting = 0;
volatile uint8_t ecg_data_ready = 0;
volatile uint8_t ppg_data_ready = 0;

volatile uint8_t transmitting_ecg = 0;
volatile uint8_t transmitting_ppg = 0;
volatile uint8_t transmitting_motion = 0;

// Buffer ADC
#define ADC_BUFFER_SIZE 10
uint16_t data_out[ADC_BUFFER_SIZE];
uint16_t data_saved[ADC_BUFFER_SIZE];

// Buffer ECG
#define ELAB_WINDOW_SIZE 1200
float ecg_raw[ELAB_WINDOW_SIZE];
float ecg_filtered[ELAB_WINDOW_SIZE];

uint16_t to_copy = 0;
uint16_t filled = 0;
uint16_t leftover = 0;

#define MAX_PEAKS 20
uint16_t peak_indices[MAX_PEAKS];
uint8_t num_peaks = 0;

float heart_rate = 0;
char ssd1306_msg[SSD1306_MSG_SIZE];

// Buffer PPG
ppg_sample ppg_sample_raw_buff[100];
float32_t ppg_filtered[100];
float32_t ppg_preprocessed[100];
uint32_t ppg_raw[100];

uint16_t ppg_count_samples = 0;

ppg_sample *hr_conf_spo2_sample = NULL;
int hr_needs_update = 0;
uint16_t HR_PPG = 0;
uint16_t spO2 = 0;
uint8_t confidence = 0;

// Ultimi 5 campioni PPG per sincronizzazione ECG
#define PPG_PER_ECG_BLOCK 5
float last_ppg[PPG_PER_ECG_BLOCK];
uint8_t last_ppg_valid = 0;

// IMU
#define MOTION_BUF_LEN 50
float32_t buf_acc_x[MOTION_BUF_LEN];
float32_t buf_acc_y[MOTION_BUF_LEN];
float32_t buf_acc_z[MOTION_BUF_LEN];

uint8_t motion_idx = 0;

float32_t mag_raw[MOTION_BUF_LEN];
float32_t mag_filtered[MOTION_BUF_LEN];

uint16_t global_steps = 0;
uint8_t global_posture = 0;

/* USER CODE END PV */


/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  MX_I2C3_Init();
  MX_I2C4_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  HAL_TIM_Base_Start_IT(&htim7);

  // Initialize the library functions
  Biosignal_Init_DMA(&hadc1, &htim2, (uint32_t*) data_out, ADC_BUFFER_SIZE);
  Print_Init(&huart2);

  PrintText("\033[2J\033[H");

  // Inizializzazione del sensore ECG
  ecg_init();

  // Inizializzazione del sensore ppg
  ppg_init(&hi2c3);
  ppg_filter_init();

  // Inizializzazione del sensore IMU
  // Configure Accelerometer: ODR 200Hz, Scale +/- 2g
/*
  uint8_t config_val = 0x80;
    if (HAL_I2C_Mem_Write(&hi2c4, LSM9DS1_ADDR, REG_CTRL_REG6_XL, I2C_MEMADD_SIZE_8BIT, &config_val, 1, 100) != HAL_OK){
        Error_Handler();
    }*/

    // INITIALIZE IIR FILTER (CMSIS-DSP)
    //motion_process_init();

  // Initialize the SSD1306 screen
  ssd1306_Init();
  ssd1306_SetContrast(0x3F);
  ssd1306_SetCursor(5, 20);
  ssd1306_WriteString("HR: ...", Font_16x26, White);
  ssd1306_UpdateScreen();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* --- PPG --- */
	  if (ppg_data_ready)
	  {
	      ppg_data_ready = 0;

	      // Leggi fino a 5 campioni
	      ppg_count_samples = get_PPG_data(ppg_sample_raw_buff);

	      if (ppg_count_samples > 0)
	      {
	          get_ir(ppg_sample_raw_buff, ppg_raw, ppg_count_samples);
	          convert_uint32_to_float(ppg_raw, ppg_preprocessed, ppg_count_samples);
	          filter(ppg_preprocessed, ppg_filtered, ppg_count_samples);

	          // Copia gli ultimi 5 campioni (o meno se n<5)
	          uint16_t start = (ppg_count_samples >= 5) ? (ppg_count_samples - 5) : 0;
	          uint16_t count = ppg_count_samples - start;

	          for (uint16_t i = 0; i < count; i++)
	              last_ppg[i] = ppg_filtered[start + i];

	          // Se meno di 5 campioni, ripeti gli ultimi
	          for (uint16_t i = count; i < 5; i++)
	              last_ppg[i] = last_ppg[count - 1];

	          last_ppg_valid = 1;
	      }
	  }

	  if (ecg_data_ready)
	  {
	      ecg_data_ready = 0;

	      to_copy = ELAB_WINDOW_SIZE - filled;
	      if (to_copy > ADC_BUFFER_SIZE) to_copy = ADC_BUFFER_SIZE;

	      ecg_convert_uint16_to_float(data_saved, ecg_raw + filled, to_copy);
	      ecg_filter(ecg_raw + filled, ecg_filtered + filled, to_copy);

	      if (last_ppg_valid)
	      {
	          float ppg_block[5];

	          // Riempie 5 campioni PPG veri (100 Hz)
	          for (int i = 0; i < 5; i++)
	              ppg_block[i] = last_ppg[0];

	          print_signals(ecg_filtered + filled, ppg_block, to_copy);
	      }

	      filled += to_copy;

	      if (filled == ELAB_WINDOW_SIZE)
			{
				ecg_find_peaks(ecg_filtered, ELAB_WINDOW_SIZE, peak_indices, &num_peaks, MAX_PEAKS);
				heart_rate = ecg_calculate_heart_rate(peak_indices, num_peaks, SAMP_FREQ);

				leftover = ADC_BUFFER_SIZE - to_copy;
				if (leftover > 0)
				{
					ecg_convert_uint16_to_float(data_saved + to_copy, ecg_raw, leftover);
				}
				filled = leftover;

				snprintf(ssd1306_msg, SSD1306_MSG_SIZE, "HR: %d", (int)round(heart_rate));
				ssd1306_Fill(Black);
				ssd1306_SetCursor(5, 20);
				ssd1306_WriteString(ssd1306_msg, Font_16x26, White);
				ssd1306_UpdateScreen();

				//HAL_UART_Transmit(&huart2, (uint8_t*)"ECG OK\r\n", 8, 50);
			}


	    }
	    /* USER CODE END WHILE */
	  /* USER CODE BEGIN 3 */
    }
	  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
// DEBUG
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == MFIO_Pin_Pin)
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
        //HAL_UART_Transmit(&huart2, (uint8_t*)"EXTI TRIGGER\r\n", 14, 100);
        ppg_data_ready = 1;
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM7)
        ppg_data_ready = 1;
}


/*
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{

	if(GPIO_Pin == MFIO_Pin_Pin)
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
		ppg_data_ready = 1;
	}
}
*/

// Callback debug minimal
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{


    // Get the biosignal from the ADC
    ReadBiosignal_DMA(data_out, data_saved, ADC_BUFFER_SIZE);

    // Set data_ready flag
    ecg_data_ready = 1;
}


// dice che è pericoloso, da capire
/*void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

    // Se stai usando più canali, resetta tutti o solo quello in uso
    transmitting_ecg = 0;
    transmitting_ppg = 0;
    transmitting_motion = 0;
}*/
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
