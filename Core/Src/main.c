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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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
 UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_rx;

/* USER CODE BEGIN PV */

#define SBUS_FRAME_LEN 25U
#define SBUS_DMA_LEN   (SBUS_FRAME_LEN + 1U)
#define SBUS_CH_COUNT  10U

typedef struct
{
    uint16_t raw[SBUS_CH_COUNT];    // 10 路原始值
    int16_t centered[SBUS_CH_COUNT]; // 10 路原始值减 1024
    uint8_t frame_lost;             // 接收机报告的丢帧标志
    uint8_t failsafe;               // 接收机报告的失控标志
    uint8_t online;                 // 1 在线，0 离线
    uint16_t last_size;             // 最近一次接收了几个字节
    uint32_t good_frames;           // 成功更新通道的次数
    uint32_t bad_frames;            // 长度或格式错误的次数
    uint32_t uart_errors;           // 串口或 DMA 错误次数
    uint32_t last_good_ms;          // 上一次正常更新通道的时刻
} SbusData;

volatile SbusData g_sbus;

static uint8_t sbus_buf[SBUS_DMA_LEN];
static volatile uint8_t sbus_need_start = 1U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void SBUS_Poll(void)
{
    // 第一次进入主循环，或者上一轮接收结束后，开启下一轮 DMA。
    if (sbus_need_start != 0U)
    {
        sbus_need_start = 0U;

        if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, sbus_buf,
                                        SBUS_DMA_LEN) == HAL_OK)
        {
            // 关掉半满中断，只处理空闲或收满。
            __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
        }
        else
        {
            sbus_need_start = 1U;
        }
    }

    // 读取这些状态时短暂关中断，避免读到两个不同帧的状态。
    uint32_t primask = __get_PRIMASK();//保存原来的状态
    __disable_irq();//把 PRIMASK 设为 1，短暂屏蔽中断

    uint32_t elapsed = HAL_GetTick() - g_sbus.last_good_ms;
    g_sbus.online = (g_sbus.good_frames != 0U &&
                     g_sbus.failsafe == 0U &&
                     elapsed < 100U);

    __set_PRIMASK(primask);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance != USART3)
    {
        return;
    }

    // DMA Normal 模式下，接收仍在进行时先退出。
   if (huart->RxState != HAL_UART_STATE_READY)
   {
    return;
    }

    // 回调返回后，主循环再启动下一轮 DMA。
    sbus_need_start = 1U;
    g_sbus.last_size = Size;

    // 等到串口空闲，核对 25 字节长度、帧头和帧尾。
    if (Size != SBUS_FRAME_LEN ||
    sbus_buf[0] != 0x0FU ||
    sbus_buf[24] != 0x00U)
     {
    g_sbus.bad_frames++;
    return;
     }

    uint8_t flags = sbus_buf[23];
    g_sbus.frame_lost = (flags & 0x04U) != 0U;
    g_sbus.failsafe   = (flags & 0x08U) != 0U;

    // 出现丢帧或失控时保留上一组正常通道值。
    if (g_sbus.frame_lost != 0U || g_sbus.failsafe != 0U)
    {
        return;
    }

    for (uint32_t ch = 0U; ch < SBUS_CH_COUNT; ch++)
    {
        uint32_t bit = ch * 11U;
        uint32_t byte = 1U + bit / 8U;

        uint32_t packed = (uint32_t)sbus_buf[byte]
                        | ((uint32_t)sbus_buf[byte + 1U] << 8U)
                        | ((uint32_t)sbus_buf[byte + 2U] << 16U);

        uint16_t raw = (uint16_t)((packed >> (bit % 8U)) & 0x07FFU);

        g_sbus.raw[ch] = raw;
        g_sbus.centered[ch] = (int16_t)((int32_t)raw - 1024);
    }

    g_sbus.last_good_ms = HAL_GetTick();
    g_sbus.good_frames++;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        g_sbus.uart_errors++;
        sbus_need_start = 1U;
    }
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
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
   SBUS_Poll(); 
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 100000;
  huart3.Init.WordLength = UART_WORDLENGTH_9B;
  huart3.Init.StopBits = UART_STOPBITS_2;
  huart3.Init.Parity = UART_PARITY_EVEN;
  huart3.Init.Mode = UART_MODE_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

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

#ifdef  USE_FULL_ASSERT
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
