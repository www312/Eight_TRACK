/**
 * @file bt_hc05.c
 */
#include "bt_hc05.h"

#include <stdio.h>
#include <string.h>

#define BT_HC05_RUN_BAUD 9600U
#define BT_HC05_RX_BUF_SZ 96U

#if BT_HC05_USE_EN_PIN
#define BT_HC05_EN_GPIO_PORT GPIOB
#define BT_HC05_EN_GPIO_PIN GPIO_PIN_12
#endif

static char s_last_rx[BT_HC05_RX_BUF_SZ];
static char s_fail_step[20];
static uint32_t s_at_baud;

static const uint32_t s_probe_bauds[] = {38400U, 9600U, 57600U, 115200U};

static void bt_set_fail(const char *step)
{
	(void)snprintf(s_fail_step, sizeof(s_fail_step), "%s", (step != NULL) ? step : "?");
}

static void bt_flush_rx(UART_HandleTypeDef *huart)
{
	uint8_t dump;
	uint32_t t0 = HAL_GetTick();

	while ((uint32_t)(HAL_GetTick() - t0) < 50U) {
		if (HAL_UART_Receive(huart, &dump, 1U, 2U) != HAL_OK) {
			break;
		}
	}
}

void BT_HC05_SetBaud(UART_HandleTypeDef *huart, uint32_t baud)
{
	if (huart == NULL) {
		return;
	}
	(void)HAL_UART_DeInit(huart);
	huart->Init.BaudRate = baud;
	if (HAL_UART_Init(huart) != HAL_OK) {
		return;
	}
	bt_flush_rx(huart);
}

void BT_HC05_EnPinInit(void)
{
#if BT_HC05_USE_EN_PIN
	GPIO_InitTypeDef gpio = {0};

	__HAL_RCC_GPIOB_CLK_ENABLE();
	HAL_GPIO_WritePin(BT_HC05_EN_GPIO_PORT, BT_HC05_EN_GPIO_PIN, GPIO_PIN_SET);
	gpio.Pin = BT_HC05_EN_GPIO_PIN;
	gpio.Mode = GPIO_MODE_OUTPUT_PP;
	gpio.Pull = GPIO_NOPULL;
	gpio.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(BT_HC05_EN_GPIO_PORT, &gpio);
#endif
}

void BT_HC05_ModulePowerCycle(void)
{
#if BT_HC05_USE_EN_PIN
	HAL_GPIO_WritePin(BT_HC05_EN_GPIO_PORT, BT_HC05_EN_GPIO_PIN, GPIO_PIN_RESET);
	HAL_Delay(400);
	HAL_GPIO_WritePin(BT_HC05_EN_GPIO_PORT, BT_HC05_EN_GPIO_PIN, GPIO_PIN_SET);
	HAL_Delay(600);
#else
	(void)0;
#endif
}

const char *BT_HC05_GetFailStep(void)
{
	return s_fail_step;
}

const char *BT_HC05_GetLastRx(void)
{
	return s_last_rx;
}

uint32_t BT_HC05_GetAtBaud(void)
{
	return s_at_baud;
}

static BT_HC05_Status bt_wait_response(UART_HandleTypeDef *huart, uint32_t timeout_ms)
{
	uint8_t buf[BT_HC05_RX_BUF_SZ];
	uint16_t n = 0U;
	uint32_t t0 = HAL_GetTick();

	memset(buf, 0, sizeof(buf));
	memset(s_last_rx, 0, sizeof(s_last_rx));

	while ((uint32_t)(HAL_GetTick() - t0) < timeout_ms) {
		uint8_t ch;

		if (HAL_UART_Receive(huart, &ch, 1U, 30U) != HAL_OK) {
			continue;
		}
		if (n < (BT_HC05_RX_BUF_SZ - 1U)) {
			buf[n++] = ch;
			buf[n] = '\0';
		}
		if (strstr((char *)buf, "OK") != NULL) {
			(void)snprintf(s_last_rx, sizeof(s_last_rx), "%s", (char *)buf);
			return BT_HC05_OK;
		}
		if (strstr((char *)buf, "ERROR") != NULL || strstr((char *)buf, "FAIL") != NULL) {
			(void)snprintf(s_last_rx, sizeof(s_last_rx), "%s", (char *)buf);
			return BT_HC05_ERR_NO_AT;
		}
	}
	if (n > 0U) {
		(void)snprintf(s_last_rx, sizeof(s_last_rx), "%s", (char *)buf);
	}
	return BT_HC05_ERR_NO_AT;
}

static BT_HC05_Status bt_send_cmd(UART_HandleTypeDef *huart, const char *cmd, uint32_t timeout_ms)
{
	size_t len;

	if (huart == NULL || cmd == NULL) {
		return BT_HC05_ERR_UART;
	}
	len = strlen(cmd);
	if (HAL_UART_Transmit(huart, (const uint8_t *)cmd, (uint16_t)len, 300U) != HAL_OK) {
		return BT_HC05_ERR_UART;
	}
	return bt_wait_response(huart, timeout_ms);
}

static int bt_probe_once(UART_HandleTypeDef *huart, uint32_t baud)
{
	BT_HC05_SetBaud(huart, baud);
	HAL_Delay(40);
	if (bt_send_cmd(huart, "AT\r\n", 700U) == BT_HC05_OK) {
		s_at_baud = baud;
		return 1;
	}
	return 0;
}

static int bt_probe_all_bauds(UART_HandleTypeDef *huart)
{
	for (uint32_t i = 0U; i < (sizeof(s_probe_bauds) / sizeof(s_probe_bauds[0])); i++) {
		if (bt_probe_once(huart, s_probe_bauds[i]) != 0) {
			return 1;
		}
	}
	return 0;
}

BT_HC05_Status BT_HC05_SetupWithKeyHold(UART_HandleTypeDef *huart, uint32_t hold_ms)
{
	BT_HC05_Status st;
	uint32_t t0;
	int got_at = 0;

	if (huart == NULL) {
		bt_set_fail("NULL");
		return BT_HC05_ERR_UART;
	}

	s_at_baud = 0U;
	bt_set_fail("NO_AT");
	memset(s_last_rx, 0, sizeof(s_last_rx));

	BT_HC05_EnPinInit();
	BT_HC05_ModulePowerCycle();

	t0 = HAL_GetTick();
	while ((uint32_t)(HAL_GetTick() - t0) < hold_ms) {
		if (bt_probe_all_bauds(huart) != 0) {
			got_at = 1;
			break;
		}
		HAL_Delay(350);
	}

	if (got_at == 0) {
		bt_set_fail("NO_AT");
		return BT_HC05_ERR_NO_AT;
	}

	BT_HC05_SetBaud(huart, s_at_baud);

	/* 彻底恢复出厂，清掉“假连接/旧绑定”导致的慢闪 */
	(void)bt_send_cmd(huart, "AT+ORGL\r\n", 1500U);
	(void)bt_send_cmd(huart, "AT+RESET\r\n", 1500U);
	HAL_Delay(1200);

	if (bt_probe_all_bauds(huart) == 0) {
		bt_set_fail("NO_AT2");
		return BT_HC05_ERR_NO_AT;
	}
	BT_HC05_SetBaud(huart, s_at_baud);

	st = bt_send_cmd(huart, "AT+ROLE=0\r\n", 1000U);
	if (st != BT_HC05_OK) {
		bt_set_fail("ROLE");
		return BT_HC05_ERR_ROLE;
	}

	(void)bt_send_cmd(huart, "AT+CMODE=1\r\n", 1000U);
	(void)bt_send_cmd(huart, "AT+NAME=HC-05\r\n", 1000U);
	(void)bt_send_cmd(huart, "AT+BIND=0,0,0,0,0,0\r\n", 1000U);
	(void)bt_send_cmd(huart, "AT+RMAAD\r\n", 1000U);

	st = bt_send_cmd(huart, "AT+UART=9600,0,0\r\n", 1000U);
	if (st != BT_HC05_OK) {
		bt_set_fail("BAUD");
		return BT_HC05_ERR_UART_BAUD;
	}

	(void)bt_send_cmd(huart, "AT+PSWD=1234\r\n", 1000U);
	(void)bt_send_cmd(huart, "AT+INIT\r\n", 1000U);

	st = bt_send_cmd(huart, "AT+RESET\r\n", 1000U);
	if (st != BT_HC05_OK) {
		bt_set_fail("RST");
		return BT_HC05_ERR_RESET;
	}

	HAL_Delay(1200);
	BT_HC05_SetBaud(huart, BT_HC05_RUN_BAUD);
	BT_HC05_ModulePowerCycle();
	HAL_Delay(500);
	bt_set_fail("OK");
	return BT_HC05_OK;
}
