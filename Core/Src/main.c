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
#include "rc522.h"
#include <string.h>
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
SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
/* --- debug probes: readable through ST-Link (see RAM addresses) --- */
volatile uint8_t  g_dbg_ver      = 0x55;   /* VersionReg(0x37), 0x90/0x91/0x92 */
volatile uint8_t  g_dbg_txctl    = 0x55;   /* TxControlReg(0x14), 0x83 expected */
volatile uint8_t  g_dbg_mode     = 0x55;   /* ModeReg(0x11), 0x3D expected */
volatile uint8_t  g_dbg_uid[4]   = {0x55, 0x55, 0x55, 0x55};
volatile uint8_t  g_dbg_card_cnt = 0;
volatile uint32_t g_dbg_bt_cnt   = 0;      /* bytes received over bluetooth */

/* --- bluetooth echo --- */
static uint8_t          bt_rx_byte;
static volatile uint8_t bt_rx_flag = 0;
static volatile uint8_t bt_rx_data = 0;

/* --- baud auto scan --- */
static const uint32_t baud_tab[5] = {9600, 38400, 115200, 19200, 57600};
static uint8_t  baud_idx    = 0;
static uint8_t  baud_locked = 0;
static uint8_t  baud_good   = 0;
static uint32_t baud_next   = 0;
volatile uint32_t g_dbg_baud = 0;      /* baud rate that got locked */

/* --- heartbeat: proves the MCU -> HC-05 -> phone path --- */
static uint32_t ping_next   = 0;
volatile uint32_t g_dbg_ping = 0;      /* number of PING sent */

/* --- last card uid (report only when it changes) --- */
static uint8_t last_uid[4]  = {0, 0, 0, 0};
static uint8_t have_last_uid = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void blink_pattern(int n, int on_ms, int off_ms);
static void uart_send_str(const char *s);
static void uart_set_baud(uint32_t baud);
static void uart_send_uid(const uint8_t *uid);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Blink n times. LED on the blue-pill is ACTIVE LOW. */
static void blink_pattern(int n, int on_ms, int off_ms)
{
  int i;
  for (i = 0; i < n; i++)
  {
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);   /* on  */
    HAL_Delay((uint32_t)on_ms);
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);     /* off */
    HAL_Delay((uint32_t)off_ms);
  }
}

static void uart_send_str(const char *s)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

/* Re-configure USART1 baud rate at run time (no CubeMX needed) */
static void uart_set_baud(uint32_t baud)
{
  huart1.Init.BaudRate = baud;
  HAL_UART_Init(&huart1);
}

/* Send "CARD:XXXXXXXX\r\n" - built by hand, no printf/libc */
static void uart_send_uid(const uint8_t *uid)
{
  static const char hex[] = "0123456789ABCDEF";
  char s[16];
  int i;

  s[0] = 'C'; s[1] = 'A'; s[2] = 'R'; s[3] = 'D'; s[4] = ':';
  for (i = 0; i < 4; i++)
  {
    s[5 + i * 2] = hex[(uid[i] >> 4) & 0x0F];
    s[6 + i * 2] = hex[uid[i] & 0x0F];
  }
  s[13] = '\r';
  s[14] = '\n';
  HAL_UART_Transmit(&huart1, (uint8_t *)s, 15, 100);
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
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  /* ---- RC522 init + version self test ----
   * LED blink at power up tells the SPI status:
   *   1 slow blink (300ms) -> SPI ok (version 0x90/0x91/0x92)
   *   5 fast blinks        -> read 0xFF (MISO floating / wrong mode)
   *   8 fast blinks        -> read 0x00 (RST low / MISO stuck low)
   */
  RC522_Init(&hspi1);
  {
    uint8_t ver = RC522_ReadVersion();
    g_dbg_ver   = ver;
    g_dbg_txctl = RC522_ReadRaw(0x14);
    g_dbg_mode  = RC522_ReadRaw(0x11);

    if (ver == 0xFFU)
    {
      blink_pattern(5, 70, 70);
    }
    else if (ver == 0x00U)
    {
      blink_pattern(8, 70, 70);
    }
    else
    {
      blink_pattern(1, 300, 200);
    }
  }

  /* ---- bluetooth ----
   * Start at 9600 (factory default). The main loop will auto-scan other
   * baud rates if nothing printable arrives, so we do not have to guess.
   */
  uart_set_baud(9600);
  baud_next  = HAL_GetTick() + 2000U;
  ping_next  = HAL_GetTick() + 1000U;
  HAL_UART_Receive_IT(&huart1, &bt_rx_byte, 1);
  uart_send_str("\r\nBOOT OK - 9600 - PING every 2s\r\n");
/* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* ===== heartbeat: send PING every 2s so the phone can verify TX ===== */
    if ((int32_t)(HAL_GetTick() - ping_next) >= 0)
    {
      ping_next = HAL_GetTick() + 2000U;
      g_dbg_ping++;
      uart_send_str("PING\r\n");
    }

    /* ===== bluetooth echo: send back every byte received ===== */
    if (bt_rx_flag)
    {
      uint8_t b;
      __disable_irq();
      b = bt_rx_data;
      bt_rx_flag = 0;
      __enable_irq();

      /* 3 printable chars in a row -> this baud rate is the right one */
      if ((b >= 0x20U) && (b <= 0x7EU))
      {
        if (baud_good < 200U)
        {
          baud_good++;
        }
        if ((baud_good >= 3U) && (baud_locked == 0U))
        {
          baud_locked = 1U;
          g_dbg_baud  = baud_tab[baud_idx];
          uart_send_str("\r\nBAUD LOCKED\r\n");
        }
      }
      else
      {
        baud_good = 0;
      }

      HAL_UART_Transmit(&huart1, &b, 1, 20);        /* echo */
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);   /* activity LED */
    }

    /* ===== RC522: report card uid over bluetooth when it changes ===== */
    {
      uint8_t uid[4];
      if (RC522_ReadUID(uid) == MI_OK)
      {
        g_dbg_uid[0] = uid[0];
        g_dbg_uid[1] = uid[1];
        g_dbg_uid[2] = uid[2];
        g_dbg_uid[3] = uid[3];
        g_dbg_card_cnt++;

        if ((have_last_uid == 0U) || (memcmp(uid, last_uid, 4) != 0))
        {
          memcpy(last_uid, uid, 4);
          have_last_uid = 1U;
          blink_pattern(3, 80, 80);   /* visible feedback: LED blinks 3 times */
          uart_send_uid(uid);         /* also report the uid over bluetooth */
        }
      }
      else
      {
        have_last_uid = 0U;
      }
    }

    HAL_Delay(50);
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
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RC522_SDA_GPIO_Port, RC522_SDA_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RC522_RST_GPIO_Port, RC522_RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RC522_SDA_Pin */
  GPIO_InitStruct.Pin = RC522_SDA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(RC522_SDA_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RC522_RST_Pin */
  GPIO_InitStruct.Pin = RC522_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RC522_RST_GPIO_Port, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* UART receive complete: one byte from HC-05 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    bt_rx_data = bt_rx_byte;
    bt_rx_flag = 1;
    g_dbg_bt_cnt++;
    HAL_UART_Receive_IT(&huart1, &bt_rx_byte, 1);
  }
}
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
