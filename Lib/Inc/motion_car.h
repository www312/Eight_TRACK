/**
 * @file motion_car.h
 */
#ifndef MOTION_CAR_H
#define MOTION_CAR_H

#include <stdint.h>

#define CAR_APB (188.0f)
/** 角速度换算增益；1.0 与官方 (Vz/1000)*APB 一致，>1 转向过猛易冲出 */
#define MOTION_SPIN_GAIN (1.0f)

/** 轮速斜坡：加速快、减速慢，避免“停一下才动一下” */
#define MOTION_WHEEL_SLEW_UP 26
#define MOTION_WHEEL_SLEW_DOWN 14
/** 内侧最低为外侧的百分比（须能带动车体） */
#define MOTION_INNER_MIN_PCT 30
/** 单轮 PWM 量纲下限（配合死区，过小会只响不转） */
#define MOTION_MIN_WHEEL_SPEED 16
#define MOTION_WHEEL_FLOOR_MAX 22
/** 仅当 vx 不低于此值时启用轮速下限 */
#define MOTION_MIN_VX_FOR_WHEEL_FLOOR 20
/** 左右轮速差上限（占 vx 的百分比），抑制 53/26 内侧空转 */
/** 基准 150 时 34%≈51 轮差；过大易抱死，直道可略升速再观察 */
#define MOTION_MAX_WHEEL_DIFF_PCT 40
#define MOTION_INNER_MIN_OF_OUTER_PCT 35

/**
 * 1：始终禁止内侧反转（弯钝、易冲）
 * 0：由 line_follow 根据 Vz 在 Motion_Car_Control 前动态决定（推荐）
 */
#define MOTION_INNER_NO_REVERSE 0

/**
 * 1：下发时交换 m1/m2 与 m3/m4（仅当实测 IIC 接线与官方相反时启用）
 * 0：m1/m2=左、m3/m4=右（与官方 EightWayTrack 一致，默认）
 */
#ifndef MOTION_SWAP_LR_MOTORS
#define MOTION_SWAP_LR_MOTORS 0
#endif

void Motion_Car_SetAllowInnerReverse(uint8_t allow);

void Motion_Car_Control(int16_t v_x, int16_t v_y, int16_t v_z);

void Motion_Car_GetLastWheels(int *l1, int *l2, int *r1, int *r2);

#endif
