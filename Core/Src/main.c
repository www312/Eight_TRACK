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
#include "bt_hc05.h"
#include "delay_dwt.h"
#include "line_telemetry.h"
#include "ir_line8.h"
#include "line_follow.h"
#include "motor_driver.h"
#include "motion_car.h"
#include "oled096.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/** OLED 刷新间隔（ms），过小会占用 I2C 影响巡线 */
#define UI_REFRESH_MS 80U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static uint32_t s_ui_last_tick;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
static void UI_ShowSplash(void);
static void UI_ShowBtSetupPrompt(void);
static void UI_ShowBtFailDetail(BT_HC05_Status st);
static void UI_ShowBtResult(const char *msg);
static void UI_RefreshOled(void);
static void Motor_HW_Init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void UI_ShowSplash(void)
{
	OLED096_NewFrame();
	OLED096_PrintASCIIString(0, 0, "LINE TRACK", (OLED096_ASCIIFont *)&oled096_afont8x6,
				OLED096_COLOR_NORMAL);
	OLED096_PrintASCIIString(0, 16, "READY", (OLED096_ASCIIFont *)&oled096_afont8x6,
				OLED096_COLOR_NORMAL);
	OLED096_ShowFrame();
	HAL_Delay(500);
}

static void UI_ShowBtSetupPrompt(void)
{
	const OLED096_ASCIIFont *font = (OLED096_ASCIIFont *)&oled096_afont8x6;

	OLED096_NewFrame();
	OLED096_PrintASCIIString(0, 0, "BT:PWR OFF", font, OLED096_COLOR_NORMAL);
	OLED096_PrintASCIIString(0, 10, "HOLD BT KEY", font, OLED096_COLOR_NORMAL);
	OLED096_PrintASCIIString(0, 20, "THEN PWR ON", font, OLED096_COLOR_NORMAL);
	OLED096_PrintASCIIString(0, 32, "KEEP 10s", font, OLED096_COLOR_NORMAL);
	OLED096_PrintASCIIString(0, 44, "TX-RX cross", font, OLED096_COLOR_NORMAL);
	OLED096_ShowFrame();
}

static void UI_ShowBtFailDetail(BT_HC05_Status st)
{
	char line[24];
	const OLED096_ASCIIFont *font = (OLED096_ASCIIFont *)&oled096_afont8x6;
	const char *rx = BT_HC05_GetLastRx();

	OLED096_NewFrame();
	OLED096_PrintASCIIString(0, 0, "BT FAIL", font, OLED096_COLOR_NORMAL);
	snprintf(line, sizeof(line), "%s", BT_HC05_GetFailStep());
	OLED096_PrintASCIIString(0, 10, line, font, OLED096_COLOR_NORMAL);
	snprintf(line, sizeof(line), "B:%lu", (unsigned long)BT_HC05_GetAtBaud());
	OLED096_PrintASCIIString(0, 20, line, font, OLED096_COLOR_NORMAL);
	if (rx[0] != '\0') {
		snprintf(line, sizeof(line), "R:%.12s", rx);
	} else {
		snprintf(line, sizeof(line), "R:(none)");
	}
	OLED096_PrintASCIIString(0, 30, line, font, OLED096_COLOR_NORMAL);
	if (st == BT_HC05_ERR_NO_AT) {
		OLED096_PrintASCIIString(0, 44, "chk wire/key", font, OLED096_COLOR_NORMAL);
	} else {
		OLED096_PrintASCIIString(0, 44, "retry", font, OLED096_COLOR_NORMAL);
	}
	OLED096_ShowFrame();
}

static void UI_ShowBtResult(const char *msg)
{
	const OLED096_ASCIIFont *font = (OLED096_ASCIIFont *)&oled096_afont8x6;

	OLED096_NewFrame();
	OLED096_PrintASCIIString(0, 16, msg, font, OLED096_COLOR_NORMAL);
	OLED096_ShowFrame();
}

static void UI_ShowBtPairingHint(void)
{
	char line[24];
	const OLED096_ASCIIFont *font = (OLED096_ASCIIFont *)&oled096_afont8x6;

	OLED096_NewFrame();
	OLED096_PrintASCIIString(0, 0, "BT PAIR NOW", font, OLED096_COLOR_NORMAL);
	OLED096_PrintASCIIString(0, 12, "phone BT ON", font, OLED096_COLOR_NORMAL);
	OLED096_PrintASCIIString(0, 24, "find HC-05", font, OLED096_COLOR_NORMAL);
	OLED096_PrintASCIIString(0, 36, "PIN 1234", font, OLED096_COLOR_NORMAL);
	snprintf(line, sizeof(line), "wait %lus", (unsigned long)(LINE_TELEMETRY_PAIRING_DELAY_MS / 1000U));
	OLED096_PrintASCIIString(0, 48, line, font, OLED096_COLOR_NORMAL);
	OLED096_ShowFrame();
}

static void UI_RefreshOled(void)
{
	char line[24];
	int8_t err;
	int16_t vz;
	int l1, l2, r1, r2;
	int sum_l;
	int sum_r;
	const OLED096_ASCIIFont *font = (OLED096_ASCIIFont *)&oled096_afont8x6;

	err = LineFollow_GetLastErr();
	vz = LineFollow_GetLastVz();
	Motion_Car_GetLastWheels(&l1, &l2, &r1, &r2);
	sum_l = l1 + l2;
	sum_r = r1 + r2;

	line[0] = 'I';
	line[1] = 'R';
	line[2] = ':';
	for (uint8_t i = 0; i < IR_LINE8_COUNT; i++) {
		line[3U + i] = (char)('0' + (IR_Line8_Value[i] & 1U));
	}
	line[11] = '\0';

	OLED096_NewFrame();
	OLED096_PrintASCIIString(0, 0, line, font, OLED096_COLOR_NORMAL);
	snprintf(line, sizeof(line), "ERR:%4d Vz:%4d", (int)err, (int)vz);
	OLED096_PrintASCIIString(0, 8, line, font, OLED096_COLOR_NORMAL);
	snprintf(line, sizeof(line), "L1:%4d L2:%4d", l1, l2);
	OLED096_PrintASCIIString(0, 16, line, font, OLED096_COLOR_NORMAL);
	snprintf(line, sizeof(line), "R1:%4d R2:%4d", r1, r2);
	OLED096_PrintASCIIString(0, 24, line, font, OLED096_COLOR_NORMAL);
	snprintf(line, sizeof(line), "SPD:%4d L%4d R%4d", (int)LineFollow_GetLastSpeed(), sum_l,
		 sum_r);
	OLED096_PrintASCIIString(0, 32, line, font, OLED096_COLOR_NORMAL);
#if LINE_FOLLOW_PID_TEST_MODE
	snprintf(line, sizeof(line), "MODE:PID TEST");
#elif LINE_FOLLOW_MINIMAL_MODE
	snprintf(line, sizeof(line), "MODE:MINIMAL");
#elif LINE_FOLLOW_SIMPLE_MODE
	snprintf(line, sizeof(line), "MODE:SIMPLE");
#else
	snprintf(line, sizeof(line), "MODE:FULL P%d", (int)LINE_FOLLOW_PRESET);
#endif
	OLED096_PrintASCIIString(0, 40, line, font, OLED096_COLOR_NORMAL);
	{
		uint32_t fr = IR_Line8_GetFrameCount();
		uint32_t age = IR_Line8_GetMsSinceLastFrame();

		if (age == 0xFFFFFFFFU) {
			snprintf(line, sizeof(line), "fr:%lu noIR", (unsigned long)fr);
		} else {
			snprintf(line, sizeof(line), "fr:%lu %lums", (unsigned long)fr,
				 (unsigned long)age);
		}
		OLED096_PrintASCIIString(0, 48, line, font, OLED096_COLOR_NORMAL);
	}
	OLED096_ShowFrame();
}

/** 310 电机参数，与 CAR_drive / 官方 CarMove 一致 */
static void Motor_HW_Init(void)
{
	control_pwm(0, 0, 0, 0);
	delay_ms(100);
	Set_motor_type(2);
	delay_ms(100);
	Set_Pluse_Phase(20);
	delay_ms(100);
	Set_Pluse_line(13);
	delay_ms(100);
	Set_Wheel_dis(48.00f);
	delay_ms(100);
	Set_motor_deadzone(1600);
	delay_ms(100);
	delay_ms(300);
	Read_10_Enconder();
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
  MX_USART1_UART_Init();
#if LINE_TELEMETRY_ENABLE
  LineTelemetry_Init(&huart1);
#endif
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  OLED096_Init();
  delay_init();

#if BT_HC05_RUN_SETUP_ON_BOOT
  {
    BT_HC05_Status bt_st;

    UI_ShowBtSetupPrompt();
    bt_st = BT_HC05_SetupWithKeyHold(&huart1, BT_HC05_KEY_HOLD_MS);
    if (bt_st == BT_HC05_OK) {
      UI_ShowBtResult("BT OK");
      HAL_Delay(1200);
      UI_ShowBtResult("PWR OFF!");
      HAL_Delay(1200);
      UI_ShowBtResult("NO KEY ON");
    } else {
      UI_ShowBtFailDetail(bt_st);
    }
    HAL_Delay(3000);
  }
#endif

  MX_USART2_UART_Init();
  IIC_Motor_Init();
  Motor_HW_Init();
  IR_Line8_Init();
  s_ui_last_tick = HAL_GetTick();
  UI_ShowSplash();
#if LINE_TELEMETRY_ENABLE && (LINE_TELEMETRY_PAIRING_DELAY_MS > 0U)
  UI_ShowBtPairingHint();
#endif
  UI_RefreshOled();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    IR_Line8_PollRx();

    LineWalking();

#if LINE_TELEMETRY_ENABLE
    LineTelemetry_Poll();
#endif

    if ((uint32_t)(HAL_GetTick() - s_ui_last_tick) >= UI_REFRESH_MS) {
      s_ui_last_tick = HAL_GetTick();
#if LINE_TELEMETRY_ENABLE && (LINE_TELEMETRY_PAIRING_DELAY_MS > 0U)
      if (LineTelemetry_IsPairingWindow() != 0U) {
        UI_ShowBtPairingHint();
      } else
#endif
      {
        UI_RefreshOled();
      }
    }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK) {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, MOTOR_SCL_Pin|MOTOR_SDA_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : MOTOR_SCL_Pin MOTOR_SDA_Pin */
  GPIO_InitStruct.Pin = MOTOR_SCL_Pin|MOTOR_SDA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
