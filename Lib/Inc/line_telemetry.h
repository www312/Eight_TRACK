/**
 * @file line_telemetry.h
 * @brief 巡线调参遥测：USART1 文本输出
 *
 * 方式 A（无线，推荐）：HC-05 常装在车上，电脑/手机蓝牙配对后开虚拟 COM，9600。
 *        跑的时候不用插线，与本模块发送格式相同。
 * 方式 B（有线）：仅调试台使用 CH340：PA9(TX)->RX，GND 共地。
 */
#ifndef LINE_TELEMETRY_H
#define LINE_TELEMETRY_H

#include "stm32f1xx_hal.h"

#ifndef LINE_TELEMETRY_ENABLE
#define LINE_TELEMETRY_ENABLE 1
#endif

/**
 * 上电后先留一段时间给手机配对（USART1 不发数据）。
 * 蓝牙连不上时保持 1；配对成功后可改 0。
 */
/** 0=上电即发遥测；配对已完成时请保持 0 */
#ifndef LINE_TELEMETRY_PAIRING_DELAY_MS
#define LINE_TELEMETRY_PAIRING_DELAY_MS 0U
#endif

/** 发送间隔（ms） */
#ifndef LINE_TELEMETRY_PERIOD_MS
#define LINE_TELEMETRY_PERIOD_MS 40U
#endif

/** 第一步自检：额外发 dbg 行（ms）；0=关闭 */
#ifndef LINE_TELEMETRY_SELFTEST_MS
#define LINE_TELEMETRY_SELFTEST_MS 500U
#endif

void LineTelemetry_Init(UART_HandleTypeDef *huart);
/** 上电配对窗口内为 1，此时 USART1 不发遥测 */
uint8_t LineTelemetry_IsPairingWindow(void);
void LineTelemetry_Poll(void);

#endif
