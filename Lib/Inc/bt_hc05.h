/**
 * @file bt_hc05.h
 * @brief HC-05（ZS-040）经 USART1 发 AT
 *
 * 接线：模块 TXD→PA10，RXD→PA9，GND 共地，EN→3.3V。
 * 操作：整车断电 → 按住模块按键 → 接电源/上电 → 全程保持按住至 OLED 结束。
 *
 * 若仍 FAIL：可把 EN 改接到 PB12（见 BT_HC05_USE_EN_PIN），由 MCU 给模块断电上电。
 */
#ifndef BT_HC05_H
#define BT_HC05_H

#include "stm32f1xx_hal.h"

/** 已成功配过一次后请保持 0，避免每次上电又发 AT */
#ifndef BT_HC05_RUN_SETUP_ON_BOOT
#define BT_HC05_RUN_SETUP_ON_BOOT 0
#endif

/** 按住按键期间轮询 AT 的总时长（ms） */
#ifndef BT_HC05_KEY_HOLD_MS
#define BT_HC05_KEY_HOLD_MS 10000U
#endif

/** 1=用 PB12 控制模块 EN（需把 EN 从 3.3V 改接到 PB12） */
#ifndef BT_HC05_USE_EN_PIN
#define BT_HC05_USE_EN_PIN 0
#endif

typedef enum {
	BT_HC05_OK = 0,
	BT_HC05_ERR_NO_AT,
	BT_HC05_ERR_ROLE,
	BT_HC05_ERR_UART_BAUD,
	BT_HC05_ERR_PSWD,
	BT_HC05_ERR_RESET,
	BT_HC05_ERR_UART,
} BT_HC05_Status;

void BT_HC05_SetBaud(UART_HandleTypeDef *huart, uint32_t baud);
void BT_HC05_EnPinInit(void);
void BT_HC05_ModulePowerCycle(void);
/** 按住模块按键上电后调用：轮询波特率并进 AT，再设从机+9600 */
BT_HC05_Status BT_HC05_SetupWithKeyHold(UART_HandleTypeDef *huart, uint32_t hold_ms);
const char *BT_HC05_GetFailStep(void);
const char *BT_HC05_GetLastRx(void);
uint32_t BT_HC05_GetAtBaud(void);

#endif
