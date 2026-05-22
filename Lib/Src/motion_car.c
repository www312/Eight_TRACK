/**
 * @file motion_car.c
 */
#include "motion_car.h"
#include "line_follow.h"
#include "motor_driver.h"
#include <stddef.h>

static int s_last_l1;
static int s_last_l2;
static int s_last_r1;
static int s_last_r2;
static int s_smooth_l1;
static int s_smooth_l2;
static int s_smooth_r1;
static int s_smooth_r2;
static uint8_t s_allow_inner_reverse;

void Motion_Car_SetAllowInnerReverse(uint8_t allow)
{
	s_allow_inner_reverse = allow;
}

static int clamp_wheel(int speed)
{
	if (speed > 1000) {
		return 1000;
	}
	if (speed < -1000) {
		return -1000;
	}
	return speed;
}

static int motion_wheel_floor(int16_t v_x)
{
	int floor;

	if (v_x < (int16_t)MOTION_MIN_VX_FOR_WHEEL_FLOOR) {
		return 0;
	}
	floor = (int)MOTION_MIN_WHEEL_SPEED;
	if (v_x > 20) {
		floor += (int)(((int16_t)v_x - 20) * 4 / 28);
	}
	if (floor > (int)MOTION_WHEEL_FLOOR_MAX) {
		floor = (int)MOTION_WHEEL_FLOOR_MAX;
	}
	return floor;
}

static int motion_slew_wheel(int target, int current)
{
	int delta = target - current;
	int slew_up = (int)MOTION_WHEEL_SLEW_UP;
	int slew_down = (int)MOTION_WHEEL_SLEW_DOWN;

	if (delta > slew_up) {
		delta = slew_up;
	} else if (delta < -slew_down) {
		delta = -slew_down;
	}
	return current + delta;
}

static int motion_apply_wheel_floor(int speed, int16_t v_x)
{
	int floor;

	if (v_x < (int16_t)MOTION_MIN_VX_FOR_WHEEL_FLOOR || speed <= 0) {
		return speed;
	}
	floor = motion_wheel_floor(v_x);
	if (speed < floor) {
		return floor;
	}
	return speed;
}

static int clamp_wheel_drive_dir(int speed, int16_t v_x)
{
	speed = clamp_wheel(speed);
	if (s_allow_inner_reverse != 0u) {
		return motion_apply_wheel_floor(speed, v_x);
	}
	if (v_x > 0 && speed < 0) {
		return 0;
	}
	if (v_x < 0 && speed > 0) {
		return 0;
	}
	return motion_apply_wheel_floor(speed, v_x);
}

static int motion_inner_min_speed(int outer)
{
	int min_side = (outer * (int)MOTION_INNER_MIN_PCT) / 100;
	int floor = motion_wheel_floor((int16_t)MOTION_MIN_VX_FOR_WHEEL_FLOOR);

	if (min_side < floor) {
		min_side = floor;
	}
	return min_side;
}

static void motion_soft_inner_pair(int *left, int *right, int16_t v_x)
{
	int min_pct = (int)MOTION_INNER_MIN_OF_OUTER_PCT;
	int min_inner;

	if (v_x <= 0) {
		return;
	}
	if (*left == 0 && *right > 0) {
		*left = motion_inner_min_speed(*right);
	} else if (*right == 0 && *left > 0) {
		*right = motion_inner_min_speed(*left);
	}
	if (*left > 0 && *right > 0) {
		if (*left < *right) {
			min_inner = (*right * min_pct) / 100;
			if (*left < min_inner) {
				*left = min_inner;
			}
		} else if (*right < *left) {
			min_inner = (*left * min_pct) / 100;
			if (*right < min_inner) {
				*right = min_inner;
			}
		}
	}
}

static void motion_ensure_forward_drive(int *left, int *right, int16_t v_x)
{
	int drive_min;

	if (v_x < (int16_t)MOTION_MIN_VX_FOR_WHEEL_FLOOR) {
		return;
	}
	drive_min = motion_wheel_floor(v_x);
	if (*left > 0 && *right > 0 && *left < drive_min && *right < drive_min) {
		*left = drive_min;
		*right = drive_min;
	}
}

static void motion_limit_wheel_diff(int *left, int *right, int16_t v_x)
{
	int max_diff;
	int mid;
	int diff;

	if (v_x <= 0) {
		return;
	}
#if LINE_FOLLOW_PID_TEST_MODE
	max_diff = ((int)v_x * (int)LINE_FOLLOW_PID_TEST_WHEEL_DIFF_PCT) / 100;
#else
	max_diff = ((int)v_x * (int)MOTION_MAX_WHEEL_DIFF_PCT) / 100;
#endif
	if (max_diff < 8) {
		return;
	}
	mid = (*left + *right) / 2;
	diff = *left - *right;
	if (diff > max_diff) {
		*left = mid + max_diff / 2;
		*right = mid - max_diff / 2;
	} else if (diff < -max_diff) {
		*left = mid - max_diff / 2;
		*right = mid + max_diff / 2;
	}
}

#if LINE_FOLLOW_SIMPLE_MODE
/** 匀速模式：保持 (L+R)/2≈vx，避免内侧压到 0 后整车明显减速 */
static void motion_preserve_avg_speed(int *raw_l, int *raw_r, int16_t v_x)
{
	int min_side;
	int sum;
	int target;

	if (v_x <= 0) {
		return;
	}
	min_side = ((int)v_x * (int)MOTION_INNER_MIN_PCT) / 100;
	if (*raw_l < min_side) {
		*raw_l = min_side;
	}
	if (*raw_r < min_side) {
		*raw_r = min_side;
	}
	sum = *raw_l + *raw_r;
	target = (int)v_x * 2;
	if (sum <= 0 || sum == target) {
		return;
	}
	*raw_l = (*raw_l * target) / sum;
	*raw_r = (*raw_r * target) / sum;
	if (*raw_l < min_side) {
		*raw_l = min_side;
	}
	if (*raw_r < min_side) {
		*raw_r = min_side;
	}
	motion_limit_wheel_diff(raw_l, raw_r, v_x);
}
#endif

static void motion_smooth_wheels(int raw_l, int raw_r)
{
#if LINE_FOLLOW_PID_TEST_MODE || LINE_FOLLOW_SIMPLE_MODE
	s_smooth_l1 = raw_l;
	s_smooth_l2 = raw_l;
	s_smooth_r1 = raw_r;
	s_smooth_r2 = raw_r;
#else
	s_smooth_l1 = motion_slew_wheel(raw_l, s_smooth_l1);
	s_smooth_l2 = s_smooth_l1;
	s_smooth_r1 = motion_slew_wheel(raw_r, s_smooth_r1);
	s_smooth_r2 = s_smooth_r1;
#endif
}

void Motion_Car_Control(int16_t v_x, int16_t v_y, int16_t v_z)
{
	int raw_l;
	int raw_r;

	(void)v_y;

	if (v_x == 0 && v_y == 0 && v_z == 0) {
		s_last_l1 = s_last_l2 = s_last_r1 = s_last_r2 = 0;
		s_smooth_l1 = s_smooth_l2 = s_smooth_r1 = s_smooth_r2 = 0;
		control_speed(0, 0, 0, 0);
		return;
	}

	/* 与 EightWayTrack 一致：左=fb+spin，右=fb-spin（m1/m2 左，m3/m4 右） */
	{
		float spin = ((float)v_z / 1000.0f) * CAR_APB * MOTION_SPIN_GAIN;

		raw_l = (int)((float)v_x + spin);
		raw_r = (int)((float)v_x - spin);
	}

	raw_l = clamp_wheel_drive_dir(raw_l, v_x);
	raw_r = clamp_wheel_drive_dir(raw_r, v_x);
#if LINE_FOLLOW_PID_TEST_MODE
	motion_limit_wheel_diff(&raw_l, &raw_r, v_x);
#elif !LINE_FOLLOW_SIMPLE_MODE
	motion_soft_inner_pair(&raw_l, &raw_r, v_x);
	motion_ensure_forward_drive(&raw_l, &raw_r, v_x);
	motion_limit_wheel_diff(&raw_l, &raw_r, v_x);
#else
	motion_preserve_avg_speed(&raw_l, &raw_r, v_x);
#endif
	motion_smooth_wheels(raw_l, raw_r);

	s_last_l1 = s_smooth_l1;
	s_last_l2 = s_smooth_l2;
	s_last_r1 = s_smooth_r1;
	s_last_r2 = s_smooth_r2;

#if MOTION_SWAP_LR_MOTORS
	control_speed((int16_t)s_last_r1, (int16_t)s_last_r2, (int16_t)s_last_l1,
		      (int16_t)s_last_l2);
#else
	control_speed((int16_t)s_last_l1, (int16_t)s_last_l2, (int16_t)s_last_r1,
		      (int16_t)s_last_r2);
#endif
}

void Motion_Car_GetLastWheels(int *l1, int *l2, int *r1, int *r2)
{
	if (l1 != NULL) {
		*l1 = s_last_l1;
	}
	if (l2 != NULL) {
		*l2 = s_last_l2;
	}
	if (r1 != NULL) {
		*r1 = s_last_r1;
	}
	if (r2 != NULL) {
		*r2 = s_last_r2;
	}
}
