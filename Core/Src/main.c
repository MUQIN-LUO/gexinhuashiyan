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

/* --- heartbeat: proves the MCU -> HC-05 -> phone path --- */
static uint32_t ping_next   = 0;
volatile uint32_t g_dbg_ping = 0;      /* number of PING sent */

/* --- servo (MG90S 360 deg, TIM2_CH1 on PA0) --- */
static TIM_HandleTypeDef htim2_servo;
static uint8_t  servo_mode  = 0;      /* 0 stop, 1 fwd, 2 rev */
static uint32_t servo_until = 0;      /* deadline in ms */
static uint16_t servo_dur_s = 3;      /* seconds per move */
static uint8_t  demo_state  = 0;      /* 0 idle, 1 fwd, 2 pause, 3 rev */
static uint8_t  t_flag      = 0;      /* parsing "T<number>" */
static uint16_t t_acc       = 0;
volatile uint16_t g_dbg_servo_us = 0; /* last pulse width written */

/* --- last card uid (report only when it changes) --- */
static uint8_t last_uid[4]  = {0, 0, 0, 0};
static uint8_t have_last_uid = 0;

/* --- helmet / lock state reported to the app --- */
static uint8_t  helmet_seen  = 0;     /* latch: 1 once a tag has been read */
static uint8_t  door_locked  = 1;     /* 1 = locked */
static uint32_t stat_next    = 0;     /* next periodic status report */

/* --- helmet presence sensor: TCRT5000 reflective sensor on PB5 ---
 * Most modules: object detected -> DO goes LOW (onboard LED lights up).
 * If yours works the other way round, change TCRT_ACTIVE_LOW to 0.
 */
#define TCRT_PORT         GPIOB
#define TCRT_PIN          GPIO_PIN_5
#define TCRT_ACTIVE_LOW   1

static uint8_t helmet_present = 0;    /* debounced presence, updated every loop */
static uint8_t tcrt_cand      = 0;    /* candidate value while debouncing */
static uint8_t tcrt_cnt       = 0;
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
static void servo_init(void);
static void servo_set(uint16_t us);
static void servo_stop(void);
static void servo_move(uint8_t fwd, uint16_t sec);
static void servo_task(void);
static void cmd_dispatch(uint8_t c);
static void uart_send_stat(void);
static void tcrt_init(void);
static void tcrt_task(void);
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

/* ================= MG90S 360 degree servo =================
 * A 360 deg servo is driven by PULSE WIDTH (not by angle):
 *   1500us -> stop
 *   <1500  -> one direction, smaller = faster
 *   >1500  -> the other direction, larger = faster
 * TIM2 is configured by hand here so the code works at any SYSCLK
 * (the prescaler is computed from the real APB1 clock).
 */
#define SERVO_STOP_US    1500U
#define SERVO_FWD_US     1100U
#define SERVO_REV_US     1900U

static void servo_init(void)
{
  GPIO_InitTypeDef   gpio = {0};
  TIM_OC_InitTypeDef oc   = {0};
  uint32_t pclk1, timclk, psc;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();

  /* PA0 -> TIM2_CH1, alternate function push-pull */
  gpio.Pin   = GPIO_PIN_0;
  gpio.Mode  = GPIO_MODE_AF_PP;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &gpio);

  /* TIM2 clock = PCLK1, doubled when the APB1 prescaler is not 1 */
  pclk1  = HAL_RCC_GetPCLK1Freq();
  timclk = pclk1;
  if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1)
  {
    timclk = pclk1 * 2U;
  }
  psc = (timclk / 1000000U) - 1U;      /* 1 tick = 1 us */

  htim2_servo.Instance               = TIM2;
  htim2_servo.Init.Prescaler         = psc;
  htim2_servo.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim2_servo.Init.Period            = 19999U;      /* 20 ms -> 50 Hz */
  htim2_servo.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim2_servo.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim2_servo);

  oc.OCMode     = TIM_OCMODE_PWM1;
  oc.Pulse      = SERVO_STOP_US;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim2_servo, &oc, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2_servo, TIM_CHANNEL_1);

  servo_set(SERVO_STOP_US);
}

static void servo_set(uint16_t us)
{
  if (us < 500U)  us = 500U;
  if (us > 2500U) us = 2500U;
  g_dbg_servo_us = us;
  __HAL_TIM_SET_COMPARE(&htim2_servo, TIM_CHANNEL_1, us);
}

static void servo_stop(void)
{
  servo_mode  = 0U;
  servo_until = 0U;
  demo_state  = 0U;
  servo_set(SERVO_STOP_US);
}

static void servo_move(uint8_t fwd, uint16_t sec)
{
  demo_state  = 0U;
  servo_mode  = (fwd != 0U) ? 1U : 2U;
  servo_until = HAL_GetTick() + (uint32_t)sec * 1000U;
  servo_set((fwd != 0U) ? SERVO_FWD_US : SERVO_REV_US);
  uart_send_str((fwd != 0U) ? "OK FWD\r\n" : "OK REV\r\n");
}

static void servo_task(void)
{
  uint32_t now = HAL_GetTick();

  if ((int32_t)(now - servo_until) < 0)
  {
    return;                            /* deadline not reached yet */
  }

  switch (demo_state)
  {
  case 0U:                             /* ordinary timed move finished */
    if (servo_mode != 0U)
    {
      servo_stop();
      uart_send_str("OK STOP\r\n");
    }
    break;

  case 1U:                             /* demo: forward done -> pause */
    servo_set(SERVO_STOP_US);
    servo_mode  = 0U;
    servo_until = now + 500U;
    demo_state  = 2U;
    break;

  case 2U:                             /* demo: pause done -> reverse */
    servo_mode  = 2U;
    servo_set(SERVO_REV_US);
    servo_until = now + (uint32_t)servo_dur_s * 1000U;
    demo_state  = 3U;
    break;

  case 3U:                             /* demo: reverse done -> stop */
    servo_stop();
    uart_send_str("OK DEMO END\r\n");
    break;

  default:
    demo_state = 0U;
    break;
  }
}

/* "STAT H=<identity> P=<present> L=<locked>\r\n"  -- consumed by the web UI */
static void uart_send_stat(void)
{
  char s[24];

  s[0] = 'S'; s[1] = 'T'; s[2] = 'A'; s[3] = 'T'; s[4] = ' ';
  s[5] = 'H'; s[6] = '='; s[7]  = (char)((helmet_seen != 0U) ? '1' : '0');
  s[8] = ' '; s[9] = 'P'; s[10] = '='; s[11] = (char)((helmet_present != 0U) ? '1' : '0');
  s[12] = ' '; s[13] = 'L'; s[14] = '='; s[15] = (char)((door_locked != 0U) ? '1' : '0');
  s[16] = '\r'; s[17] = '\n';

  HAL_UART_Transmit(&huart1, (uint8_t *)s, 18, 100);
}

/* ---------------- TCRT5000 helmet presence sensor (PB5) ---------------- */
static void tcrt_init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();

  gpio.Pin  = TCRT_PIN;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;          /* module output is open collector */
  HAL_GPIO_Init(TCRT_PORT, &gpio);
}

/* raw presence: 1 = helmet reflection detected */
static uint8_t tcrt_raw(void)
{
  uint8_t lvl = (HAL_GPIO_ReadPin(TCRT_PORT, TCRT_PIN) == GPIO_PIN_SET) ? 1U : 0U;

#if TCRT_ACTIVE_LOW
  return (lvl != 0U) ? 0U : 1U;
#else
  return lvl;
#endif
}

/* sample every loop (~50ms); 3 consistent samples -> update
 *
 * IMPORTANT: the identity latch is ONLY valid while the helmet is physically
 * present. As soon as the IR sensor reports "nothing there", the RC522
 * result is invalidated and the helmet must be scanned again when it comes
 * back. So "in place" == (RC522 ok) AND (IR object). Anything else is out.
 */
static void tcrt_task(void)
{
  uint8_t v = tcrt_raw();

  if (v == tcrt_cand)
  {
    if (tcrt_cnt < 8U)
    {
      tcrt_cnt++;
    }
    if (tcrt_cnt >= 3U)
    {
      helmet_present = tcrt_cand;

      if (helmet_present == 0U)
      {
        helmet_seen = 0U;      /* object gone -> identity cleared */
      }
    }
  }
  else
  {
    tcrt_cand = v;
    tcrt_cnt  = 0U;
  }
}

/* One received byte -> one command
 *   F  forward  for servo_dur_s seconds
 *   R  reverse  for servo_dur_s seconds
 *   S  stop now
 *   A  demo: fwd -> pause 0.5s -> rev -> stop
 *   T5 set duration to 5 seconds (T followed by digits)
 *   + / -  trim the stop point by +-10 us
 *   ?  report current mode
 */
static void cmd_dispatch(uint8_t c)
{
  if ((c >= '0') && (c <= '9'))
  {
    if (t_flag != 0U)
    {
      t_acc = (uint16_t)(t_acc * 10U + (uint16_t)(c - '0'));
      if (t_acc > 60U)
      {
        t_acc = 60U;
      }
    }
    return;
  }

  if (t_flag != 0U)                    /* a non-digit ends "T<number>" */
  {
    t_flag = 0U;
    if (t_acc >= 1U)
    {
      servo_dur_s = t_acc;
    }
    t_acc = 0U;
  }

  switch (c)
  {
  case 'F': case 'f':
  case 'U': case 'u':                  /* unlock: forward */
    door_locked = 0U;
    servo_move(1U, servo_dur_s);
    uart_send_stat();
    break;

  case 'R': case 'r':
  case 'L': case 'l':                  /* lock: reverse */
    door_locked = 1U;
    servo_move(0U, servo_dur_s);
    uart_send_stat();
    break;

  case 'C': case 'c':                  /* clear the helmet latch */
    helmet_seen = 0U;
    uart_send_str("OK CLR\r\n");
    uart_send_stat();
    break;

  case 'A': case 'a':
    servo_mode  = 1U;
    servo_set(SERVO_FWD_US);
    servo_until = HAL_GetTick() + (uint32_t)servo_dur_s * 1000U;
    demo_state  = 1U;
    uart_send_str("OK DEMO\r\n");
    break;

  case 'T': case 't':
    t_flag = 1U;
    t_acc  = 0U;
    break;

  case '?':
    if (servo_mode == 1U)      uart_send_str("MODE FWD\r\n");
    else if (servo_mode == 2U) uart_send_str("MODE REV\r\n");
    else                       uart_send_str("MODE STOP\r\n");
    break;

  case '\r': case '\n':
    break;

  default:
    uart_send_str("?\r\n");
    break;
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

  /* ---- servo: MG90S 360 on PA0 / TIM2_CH1 ---- */
  servo_init();

  /* ---- helmet presence sensor: TCRT5000 on PB5 ---- */
  tcrt_init();

  /* ---- bluetooth ----
   * Start at 9600 (factory default).
   */
  uart_set_baud(9600);
  ping_next  = HAL_GetTick() + 3000U;
  stat_next  = HAL_GetTick() + 1000U;
  HAL_UART_Receive_IT(&huart1, &bt_rx_byte, 1);
  uart_send_str("\r\nBOOT OK - helmet lock ready\r\n");
  uart_send_str("U=unlock L=lock C=clear ?=stat\r\n");
/* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* ===== status to the app every 1s (also acts as link heartbeat) ===== */
    if ((int32_t)(HAL_GetTick() - stat_next) >= 0)
    {
      stat_next = HAL_GetTick() + 1000U;
      uart_send_stat();
    }

    /* ===== bluetooth: one received byte -> one servo command ===== */
    if (bt_rx_flag)
    {
      uint8_t b;
      __disable_irq();
      b = bt_rx_data;
      bt_rx_flag = 0;
      __enable_irq();

      cmd_dispatch(b);
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);   /* activity LED */
    }

    /* ===== servo timing (non blocking) ===== */
    servo_task();

    /* ===== TCRT5000 presence sampling ===== */
    tcrt_task();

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
          helmet_seen   = 1U;         /* latch: helmet was detected at least once */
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
