/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "logic_analyzer_usb.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

#define ADC_FRAME_SAMPLES   200U
#define ADC_DMA_SAMPLES     (ADC_FRAME_SAMPLES * 2U)
#define DIGITAL_FRAME_SAMPLES 200U
#define DIGITAL_DMA_SAMPLES   (DIGITAL_FRAME_SAMPLES * 2U)

static uint16_t adc_samples[ADC_DMA_SAMPLES];
static volatile uint8_t adc_ready_mask;
static uint8_t digital_samples[DIGITAL_DMA_SAMPLES];
static volatile uint16_t digital_write_index;
static volatile uint8_t digital_ready_mask;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void AdcUsb_Process(void)
{
  uint8_t ready_mask;

  if (!LogicAnalyzerUsb_IsCaptureRequested() ||
      (LogicAnalyzerUsb_GetCaptureMode() != LOGIC_USB_MODE_ANALOG))
  {
    adc_ready_mask = 0U;
    return;
  }

  ready_mask = adc_ready_mask;
  if ((ready_mask & 0x01U) != 0U)
  {
    if (LogicAnalyzerUsb_SendSamples((const uint8_t *)&adc_samples[0],
                                     ADC_FRAME_SAMPLES * sizeof(adc_samples[0])))
    {
      adc_ready_mask &= (uint8_t)~0x01U;
    }
  }
  else if ((ready_mask & 0x02U) != 0U)
  {
    if (LogicAnalyzerUsb_SendSamples((const uint8_t *)&adc_samples[ADC_FRAME_SAMPLES],
                                     ADC_FRAME_SAMPLES * sizeof(adc_samples[0])))
    {
      adc_ready_mask &= (uint8_t)~0x02U;
    }
  }
}

static uint8_t Digital_ReadInputs(void)
{
  uint32_t port_d = GPIOD->IDR;
  uint32_t port_b = GPIOB->IDR;

  return (uint8_t)(((port_d >> 8U) & 0x07U) |
                   ((port_d >> 9U) & 0x08U) |
                   ((port_d >> 9U) & 0x70U) |
                   ((port_b & GPIO_PIN_3) ? 0x80U : 0U));
}

static void DigitalUsb_Process(void)
{
  uint8_t ready_mask;

  if (!LogicAnalyzerUsb_IsCaptureRequested() ||
      (LogicAnalyzerUsb_GetCaptureMode() != LOGIC_USB_MODE_DIGITAL))
  {
    digital_ready_mask = 0U;
    return;
  }

  ready_mask = digital_ready_mask;
  if ((ready_mask & 0x01U) != 0U)
  {
    if (LogicAnalyzerUsb_SendSamples(&digital_samples[0], DIGITAL_FRAME_SAMPLES))
    {
      digital_ready_mask &= (uint8_t)~0x01U;
    }
  }
  else if ((ready_mask & 0x02U) != 0U)
  {
    if (LogicAnalyzerUsb_SendSamples(&digital_samples[DIGITAL_FRAME_SAMPLES], DIGITAL_FRAME_SAMPLES))
    {
      digital_ready_mask &= (uint8_t)~0x02U;
    }
  }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc == &hadc1)
  {
    adc_ready_mask |= 0x01U;
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc == &hadc1)
  {
    adc_ready_mask |= 0x02U;
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  uint16_t index;

  if ((htim != &htim2) || !LogicAnalyzerUsb_IsCaptureRequested() ||
      (LogicAnalyzerUsb_GetCaptureMode() != LOGIC_USB_MODE_DIGITAL))
  {
    return;
  }

  index = digital_write_index;
  digital_samples[index] = Digital_ReadInputs();
  index++;

  if (index == DIGITAL_FRAME_SAMPLES)
  {
    digital_ready_mask |= 0x01U;
  }
  else if (index == DIGITAL_DMA_SAMPLES)
  {
    digital_ready_mask |= 0x02U;
    index = 0U;
  }
  digital_write_index = index;
}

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
  MX_USB_DEVICE_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  LogicAnalyzerUsb_Init();
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_samples, ADC_DMA_SAMPLES) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    LogicAnalyzerUsb_Process();
    AdcUsb_Process();
    DigitalUsb_Process();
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV4;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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
