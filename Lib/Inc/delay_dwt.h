/**
 * @file delay_dwt.h
 * @brief 与 HAL 共存的延时：us 用 DWT，ms 用 HAL_Delay（依赖 SysTick 1ms）
 */
#ifndef DELAY_DWT_H
#define DELAY_DWT_H

#include <stdint.h>

void delay_init(void);
void delay_ms(uint16_t nms);
void delay_us(uint32_t nus);

#endif
