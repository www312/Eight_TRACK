/**
 * @file line_telemetry.c
 * @brief 文本行：err,vz,spd,ir8,l1,l2,r1,r2,cross
 */
#include "line_telemetry.h"

#include "ir_line8.h"
#include "line_follow.h"
#include "motion_car.h"

#include <stdio.h>
#include <string.h>

#if LINE_TELEMETRY_ENABLE

static UART_HandleTypeDef *s_huart;
static uint32_t s_last_ms;
static uint32_t s_boot_ms;
static uint32_t s_selftest_last_ms;

void LineTelemetry_Init(UART_HandleTypeDef *huart)
{
#if LINE_FOLLOW_PID_TEST_MODE
	static const char boot_msg[] = "Eight_TRACK boot pid_test=1\r\n";
#elif LINE_FOLLOW_MINIMAL_MODE
	static const char boot_msg[] = "Eight_TRACK boot minimal=1 base=300\r\n";
#elif LINE_FOLLOW_SIMPLE_MODE
	static const char boot_msg[] = "Eight_TRACK boot simple=1 vx=40\r\n";
#else
	char boot_msg[48];
	int n;

	n = snprintf(boot_msg, sizeof(boot_msg),
		     "Eight_TRACK boot full=1 base=%d\r\n",
		     (int)LINE_FOLLOW_SPEED_BASELINE);
	if (n < 0 || n >= (int)sizeof(boot_msg)) {
		(void)strncpy(boot_msg, "Eight_TRACK boot full=1 base=300\r\n",
			      sizeof(boot_msg) - 1U);
		boot_msg[sizeof(boot_msg) - 1U] = '\0';
	}
#endif

	s_huart = huart;
	s_last_ms = 0U;
	s_selftest_last_ms = 0U;
	s_boot_ms = HAL_GetTick();

	if (huart != NULL) {
#if LINE_FOLLOW_PID_TEST_MODE || LINE_FOLLOW_SIMPLE_MODE || LINE_FOLLOW_MINIMAL_MODE
		(void)HAL_UART_Transmit(huart, (const uint8_t *)boot_msg,
					(uint16_t)(sizeof(boot_msg) - 1U), 200U);
#else
		(void)HAL_UART_Transmit(huart, (const uint8_t *)boot_msg,
					(uint16_t)strlen(boot_msg), 200U);
#endif
	}
}

uint8_t LineTelemetry_IsPairingWindow(void)
{
	if (LINE_TELEMETRY_PAIRING_DELAY_MS == 0U) {
		return 0U;
	}
	return ((uint32_t)(HAL_GetTick() - s_boot_ms) < (uint32_t)LINE_TELEMETRY_PAIRING_DELAY_MS)
		       ? 1U
		       : 0U;
}

void LineTelemetry_Poll(void)
{
	char line[80];
	int8_t err;
	int16_t vz;
	int16_t spd;
	int l1, l2, r1, r2;
	uint32_t now;
	size_t len;

	if (s_huart == NULL) {
		return;
	}
	if (LineTelemetry_IsPairingWindow() != 0U) {
		return;
	}

	now = HAL_GetTick();
	if ((uint32_t)(now - s_last_ms) < (uint32_t)LINE_TELEMETRY_PERIOD_MS) {
		return;
	}
	s_last_ms = now;

	err = LineFollow_GetLastErr();
	vz = LineFollow_GetLastVz();
	spd = LineFollow_GetLastSpeed();
	Motion_Car_GetLastWheels(&l1, &l2, &r1, &r2);

	(void)snprintf(line, sizeof(line),
		       "err:%d vz:%d spd:%d ir:%d%d%d%d%d%d%d%d cr:%u L:%d,%d R:%d,%d\r\n",
		       (int)err, (int)vz, (int)spd, (int)(IR_Line8_Value[0] & 1U),
		       (int)(IR_Line8_Value[1] & 1U), (int)(IR_Line8_Value[2] & 1U),
		       (int)(IR_Line8_Value[3] & 1U), (int)(IR_Line8_Value[4] & 1U),
		       (int)(IR_Line8_Value[5] & 1U), (int)(IR_Line8_Value[6] & 1U),
		       (int)(IR_Line8_Value[7] & 1U), (unsigned)LineFollow_IsCrossLeftActive(),
		       l1, l2, r1, r2);

	len = strlen(line);
	if (len > 0U) {
		(void)HAL_UART_Transmit(s_huart, (const uint8_t *)line, (uint16_t)len, 200U);
	}

#if LINE_TELEMETRY_SELFTEST_MS > 0U
	if ((uint32_t)(now - s_selftest_last_ms) >= (uint32_t)LINE_TELEMETRY_SELFTEST_MS) {
		char dbg[72];
		uint32_t fr = IR_Line8_GetFrameCount();
		uint32_t age = IR_Line8_GetMsSinceLastFrame();
		int n;

		s_selftest_last_ms = now;
		if (age == 0xFFFFFFFFU) {
			n = snprintf(dbg, sizeof(dbg),
				     "dbg:fr=%lu age=none ir:%d%d%d%d%d%d%d%d\r\n",
				     (unsigned long)fr, (int)(IR_Line8_Value[0] & 1U),
				     (int)(IR_Line8_Value[1] & 1U), (int)(IR_Line8_Value[2] & 1U),
				     (int)(IR_Line8_Value[3] & 1U), (int)(IR_Line8_Value[4] & 1U),
				     (int)(IR_Line8_Value[5] & 1U), (int)(IR_Line8_Value[6] & 1U),
				     (int)(IR_Line8_Value[7] & 1U));
		} else {
			n = snprintf(dbg, sizeof(dbg),
				     "dbg:fr=%lu age=%lu ir:%d%d%d%d%d%d%d%d\r\n",
				     (unsigned long)fr, (unsigned long)age,
				     (int)(IR_Line8_Value[0] & 1U), (int)(IR_Line8_Value[1] & 1U),
				     (int)(IR_Line8_Value[2] & 1U), (int)(IR_Line8_Value[3] & 1U),
				     (int)(IR_Line8_Value[4] & 1U), (int)(IR_Line8_Value[5] & 1U),
				     (int)(IR_Line8_Value[6] & 1U), (int)(IR_Line8_Value[7] & 1U));
		}
		if (n > 0 && (size_t)n < sizeof(dbg)) {
			(void)HAL_UART_Transmit(s_huart, (const uint8_t *)dbg, (uint16_t)n, 200U);
		}
	}
#endif
}

#else

void LineTelemetry_Init(UART_HandleTypeDef *huart)
{
	(void)huart;
}

void LineTelemetry_Poll(void)
{
}

#endif
