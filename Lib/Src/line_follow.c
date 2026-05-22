/**
 * @file line_follow.c
 * @brief 图案表（同 CAR_drive，无 delay）+ 加权 werr 兜底 + 弯里减速 + 条件内侧反转
 */
#include "line_follow.h"
#include "ir_line8.h"
#include "motion_car.h"
#include "stm32f1xx_hal.h"

#define IRTRACK_TURN_KP LINE_FOLLOW_TURN_KP
#define IRTRACK_TURN_KI LINE_FOLLOW_TURN_KI
#define IRTRACK_TURN_KD LINE_FOLLOW_TURN_KD
#define IRTRACK_I_MAX (80.0f)

static const int8_t s_weights[8] = {
	LINE_FOLLOW_WEIGHT_1,
	LINE_FOLLOW_WEIGHT_2,
	LINE_FOLLOW_WEIGHT_3,
	LINE_FOLLOW_WEIGHT_4,
	LINE_FOLLOW_WEIGHT_5,
	LINE_FOLLOW_WEIGHT_6,
	LINE_FOLLOW_WEIGHT_7,
	LINE_FOLLOW_WEIGHT_8,
};

static int8_t s_last_err;
static int8_t s_lost_err;
static int16_t s_last_vz;
static int16_t s_last_speed;
static int16_t s_vx_smooth;
static int16_t s_vz_smooth;
static int8_t s_pid_error_last;
static float s_pid_integral;
static uint8_t s_all_white_cnt;
static uint8_t s_ir_white_cnt;
static uint8_t s_ir_black_cnt;
static uint8_t s_prev_black_cnt;
static int8_t s_last_werr;
static uint8_t s_white_hold_active;
#if !LINE_FOLLOW_SIMPLE_MODE && !LINE_FOLLOW_MINIMAL_MODE
static int8_t s_err_sign_last;
static uint8_t s_curve_decel_latch;
#endif

static int8_t line_follow_abs8(int8_t v);

#if LINE_FOLLOW_SIMPLE_MODE || LINE_FOLLOW_PID_TEST_MODE || LINE_FOLLOW_MINIMAL_MODE
static uint8_t line_follow_need_aggressive_turn(void)
{
	return 0u;
}
#else
/**
 * 11100111 仅 2 路黑但 werr≈0，不能只因 black_cnt≤4 就当弯口（否则直道 Vz 过大打滑）。
 */
static uint8_t line_follow_need_aggressive_turn(void)
{
	int8_t aw = line_follow_abs8(s_last_werr);

	if (s_ir_black_cnt > (uint8_t)LINE_FOLLOW_APPROACH_BLACK_MAX) {
		return 0u;
	}
	if (aw >= (int8_t)LINE_FOLLOW_APPROACH_WERR_THRESH) {
		return 1u;
	}
	/* 165150：11100011 仅轻微偏线 aw≈3 勿当急弯，否则 vz 顶格后 spd 又拉回 150 冲出 */
	if (s_ir_black_cnt <= 2U && aw >= 4) {
		return 1u;
	}
	return 0u;
}

/** 允许加速到 LINE_FOLLOW_SPEED：err/vz 须先回正（防 165150：err=2 仍 vz=108 就 spd=150） */
static uint8_t line_follow_ready_for_cruise(void)
{
	int16_t vz = s_vz_smooth;

	if (line_follow_abs8(s_last_err) > 1) {
		return 0u;
	}
	if (line_follow_abs8(s_last_werr) > (int8_t)LINE_FOLLOW_CRUISE_WERR_MAX) {
		return 0u;
	}
	if (vz < 0) {
		vz = (int16_t)(-vz);
	}
	if (vz > (int16_t)LINE_FOLLOW_CRUISE_VZ_MAX) {
		return 0u;
	}
	return 1u;
}

static uint8_t line_follow_ready_to_release_latch(void)
{
	int16_t vz = s_vz_smooth;

	if (line_follow_abs8(s_last_err) > 1) {
		return 0u;
	}
	if (line_follow_abs8(s_last_werr) > (int8_t)LINE_FOLLOW_CRUISE_WERR_MAX) {
		return 0u;
	}
	if (vz < 0) {
		vz = (int16_t)(-vz);
	}
	if (vz > (int16_t)LINE_FOLLOW_CRUISE_LATCH_VZ_MAX) {
		return 0u;
	}
	return 1u;
}

/** 171443/172326：11100111 长直道；至少 1 路黑（全白 11111111 不算直道） */
static uint8_t line_follow_is_straight_cruise(void)
{
	if (s_ir_black_cnt < 1U) {
		return 0u;
	}
	if (s_ir_white_cnt < (uint8_t)LINE_FOLLOW_STRAIGHT_CRUISE_WHITE_MIN) {
		return 0u;
	}
	if (s_ir_black_cnt > (uint8_t)LINE_FOLLOW_STRAIGHT_CRUISE_BLACK_MAX) {
		return 0u;
	}
	if (line_follow_abs8(s_last_werr) > (int8_t)LINE_FOLLOW_STRAIGHT_CRUISE_WERR_MAX) {
		return 0u;
	}
	return 1u;
}

/** 172326：遥测 err=2、vz≈0 时仍被压到 180（用原始 err，不看 werr） */
static uint8_t line_follow_wants_full_straight_speed(void)
{
	int16_t vz_abs = s_vz_smooth;

	if (line_follow_abs8(s_last_err) > (int8_t)LINE_FOLLOW_STRAIGHT_FULLSPD_ERR_MAX) {
		return 0u;
	}
	if (vz_abs < 0) {
		vz_abs = (int16_t)(-vz_abs);
	}
	if (vz_abs > (int16_t)LINE_FOLLOW_STRAIGHT_FULLSPD_VZ_MAX) {
		return 0u;
	}
	if (s_ir_black_cnt < 1U) {
		return 0u;
	}
	return 1u;
}

static int8_t line_follow_cap_straight_noise_err(int8_t err, uint8_t white_cnt, uint8_t black_cnt)
{
	int8_t lim = (int8_t)LINE_FOLLOW_STRAIGHT_NOISE_ERR_MAX;
	int8_t ae = line_follow_abs8(err);

	if (line_follow_is_straight_cruise() != 0u) {
		lim = (int8_t)LINE_FOLLOW_STRAIGHT_NOISE_ERR_MAX;
	} else if (black_cnt >= 1U
		   && white_cnt >= (uint8_t)LINE_FOLLOW_STRAIGHT_CRUISE_WHITE_MIN
		   && black_cnt <= (uint8_t)LINE_FOLLOW_STRAIGHT_CRUISE_BLACK_MAX) {
		lim = (int8_t)LINE_FOLLOW_STRAIGHT_NOISE_ERR_MAX;
	} else {
		return err;
	}
	if (ae <= lim) {
		return err;
	}
	if (err > lim) {
		return lim;
	}
	return (int8_t)(-lim);
}
#endif

#if LINE_FOLLOW_CROSS_LEFT_ENABLE
typedef enum {
	LINE_CROSS_IDLE = 0,
	LINE_CROSS_LEFT_TURN,
	LINE_CROSS_COOLDOWN
} line_cross_state_t;

static line_cross_state_t s_cross_state;
static uint32_t s_cross_detect_start_ms;
static uint32_t s_cross_turn_start_ms;
static uint32_t s_cross_cooldown_start_ms;
#endif

static float PID_IR_Calc(int8_t actual_value)
{
	float out;
	float kp;
	float ki;
	float kd;
	float d_term;
	int8_t error;
	int8_t ae;

	error = actual_value;
	ae = line_follow_abs8(error);
	kp = (float)IRTRACK_TURN_KP;
	ki = (float)IRTRACK_TURN_KI;
	kd = (float)IRTRACK_TURN_KD;

	if (ae <= (int8_t)LINE_FOLLOW_STRAIGHT_ERR_MAX
	    && line_follow_need_aggressive_turn() == 0u) {
		kp = kp * (float)LINE_FOLLOW_STRAIGHT_KP_PCT / 100.0f;
		ki = 0.0f;
		kd = kd * (float)LINE_FOLLOW_STRAIGHT_KD_PCT / 100.0f;
	}

	if (ki != 0.0f) {
		s_pid_integral += (float)error;
		if (s_pid_integral > IRTRACK_I_MAX) {
			s_pid_integral = IRTRACK_I_MAX;
		} else if (s_pid_integral < -IRTRACK_I_MAX) {
			s_pid_integral = -IRTRACK_I_MAX;
		}
	}

	d_term = (float)(error - s_pid_error_last) * kd;
	if (ae <= (int8_t)LINE_FOLLOW_STRAIGHT_ERR_MAX
	    && line_follow_need_aggressive_turn() == 0u) {
		if (d_term > (float)LINE_FOLLOW_STRAIGHT_D_MAX) {
			d_term = (float)LINE_FOLLOW_STRAIGHT_D_MAX;
		} else if (d_term < -(float)LINE_FOLLOW_STRAIGHT_D_MAX) {
			d_term = -(float)LINE_FOLLOW_STRAIGHT_D_MAX;
		}
	}

	out = (float)error * kp + ki * s_pid_integral + d_term;
	s_pid_error_last = error;
	return out;
}

static void PID_IR_Clear(void)
{
	s_pid_error_last = 0;
	s_pid_integral = 0.0f;
}

static int8_t line_follow_abs8(int8_t v)
{
	return (v < 0) ? (int8_t)(-v) : v;
}

static int8_t line_follow_clamp_err(int16_t v)
{
	if (v > 15) {
		return 15;
	}
	if (v < -15) {
		return -15;
	}
	return (int8_t)v;
}

static int16_t line_follow_clamp_vz(int vz)
{
	if (LINE_FOLLOW_VZ_MAX <= 0) {
		return (int16_t)vz;
	}
	if (vz > LINE_FOLLOW_VZ_MAX) {
		return (int16_t)LINE_FOLLOW_VZ_MAX;
	}
	if (vz < -LINE_FOLLOW_VZ_MAX) {
		return (int16_t)(-LINE_FOLLOW_VZ_MAX);
	}
	return (int16_t)vz;
}

#if !LINE_FOLLOW_SIMPLE_MODE && !LINE_FOLLOW_PID_TEST_MODE && !LINE_FOLLOW_MINIMAL_MODE
static int16_t line_follow_speed_for_err(int16_t base, int8_t err)
{
	int8_t ae = line_follow_abs8(err);

	if (ae > (int8_t)LINE_FOLLOW_SLOW_ERR_START) {
		int16_t pct = (int16_t)100
			- (int16_t)((int16_t)(ae - LINE_FOLLOW_SLOW_ERR_START)
				    * LINE_FOLLOW_SLOW_ERR_STEP);
		if (pct < (int16_t)LINE_FOLLOW_SLOW_SPEED_MIN_PCT) {
			pct = (int16_t)LINE_FOLLOW_SLOW_SPEED_MIN_PCT;
		}
		return (int16_t)((base * pct) / 100);
	}
	return base;
}

static int16_t line_follow_slew_vx(int16_t target, int8_t err_ctrl)
{
	int16_t delta = (int16_t)(target - s_vx_smooth);
	int16_t slew_max;

	if (target > s_vx_smooth) {
		slew_max = (int16_t)LINE_FOLLOW_VX_SLEW_UP;
		if (line_follow_wants_full_straight_speed() != 0u
		    && target >= (int16_t)LINE_FOLLOW_SPEED) {
			slew_max = (int16_t)(slew_max + slew_max / 2);
		}
	} else if (line_follow_abs8(err_ctrl) >= 6) {
		slew_max = (int16_t)LINE_FOLLOW_VX_SLEW_BRAKE;
	} else {
		slew_max = (int16_t)LINE_FOLLOW_VX_SLEW_DOWN;
	}
	if (delta > slew_max) {
		delta = slew_max;
	} else if (delta < -slew_max) {
		delta = (int16_t)(-slew_max);
	}
	s_vx_smooth = (int16_t)(s_vx_smooth + delta);
	return s_vx_smooth;
}
#endif /* !SIMPLE && !PID_TEST && !MINIMAL */

static int16_t line_follow_apply_steer_sign(int16_t vz)
{
	return (int16_t)((int32_t)vz * (int32_t)LINE_FOLLOW_STEER_SIGN);
}

static uint8_t ir_line8_all_white(const uint8_t *v)
{
	for (uint8_t i = 0U; i < 8U; i++) {
		if (v[i] != 1U) {
			return 0u;
		}
	}
	return 1u;
}

static uint8_t ir_line8_white_count(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
				    uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8)
{
	const uint8_t xs[8] = {x1, x2, x3, x4, x5, x6, x7, x8};
	uint8_t n = 0U;

	for (uint8_t i = 0U; i < 8U; i++) {
		if (xs[i] == 1U) {
			n++;
		}
	}
	return n;
}

#if LINE_FOLLOW_CROSS_LEFT_ENABLE
static uint8_t ir_line8_black_count(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4, uint8_t x5,
				    uint8_t x6, uint8_t x7, uint8_t x8)
{
	const uint8_t xs[8] = {x1, x2, x3, x4, x5, x6, x7, x8};
	uint8_t n = 0U;

	for (uint8_t i = 0U; i < 8U; i++) {
		if (xs[i] == 0U) {
			n++;
		}
	}
	return n;
}

/** 十字/宽黑区：全黑、6 路以上黑、或两侧同时压线（原图案表会当直行） */
static uint8_t line_follow_is_cross_detect(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
					   uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8)
{
	uint8_t bc = ir_line8_black_count(x1, x2, x3, x4, x5, x6, x7, x8);

	if (bc >= 8U) {
		return 1u;
	}
	if (bc >= (uint8_t)LINE_FOLLOW_CROSS_BLACK_CNT_MIN) {
		return 1u;
	}
	/* 两侧同时压线且中间至少一路黑：典型十字路口，不是普通宽直道 */
	if (x1 == 0U && x2 == 0U && x7 == 0U && x8 == 0U
	    && (x3 == 0U || x4 == 0U || x5 == 0U || x6 == 0U)) {
		return 1u;
	}
	if (x3 == 0U && x4 == 0U && x5 == 0U && x6 == 0U && bc >= 5U) {
		return 1u;
	}
	return 0u;
}

static void line_follow_cross_drive_left(void)
{
	s_last_err = -15;
	s_last_speed = (int16_t)LINE_FOLLOW_CROSS_SPEED;
	s_last_vz = (int16_t)LINE_FOLLOW_CROSS_LEFT_VZ;
	Motion_Car_SetAllowInnerReverse(1u);
	Motion_Car_Control((int16_t)LINE_FOLLOW_CROSS_SPEED, 0, (int16_t)LINE_FOLLOW_CROSS_LEFT_VZ);
}

static uint8_t line_follow_cross_left_exit(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
					   uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8)
{
	uint32_t elapsed;
	uint8_t bc;

	elapsed = (uint32_t)(HAL_GetTick() - s_cross_turn_start_ms);
	if (elapsed < (uint32_t)LINE_FOLLOW_CROSS_LEFT_MIN_MS) {
		return 0u;
	}

	bc = ir_line8_black_count(x1, x2, x3, x4, x5, x6, x7, x8);
	/* 仍在十字厚黑区，继续转 */
	if (bc >= 7U || ir_line8_all_black(x1, x2, x3, x4, x5, x6, x7, x8) != 0u) {
		return 0u;
	}
	/* 已离开道口中心，左侧探头抓到左转支路 */
	if (bc <= 5U && (x1 == 0U || x2 == 0U)) {
		return 1u;
	}
	return 0u;
}

static void line_follow_cross_begin_left(void)
{
	s_cross_state = LINE_CROSS_LEFT_TURN;
	s_cross_turn_start_ms = HAL_GetTick();
	s_cross_detect_start_ms = 0U;
	PID_IR_Clear();
}

static uint8_t line_follow_cross_left_step(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
					   uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8)
{
	uint32_t now = HAL_GetTick();

	if (line_follow_cross_left_exit(x1, x2, x3, x4, x5, x6, x7, x8) != 0u) {
		s_cross_state = LINE_CROSS_COOLDOWN;
		s_cross_cooldown_start_ms = now;
		return 0u;
	}
	if ((uint32_t)(now - s_cross_turn_start_ms) >= (uint32_t)LINE_FOLLOW_CROSS_LEFT_MAX_MS) {
		s_cross_state = LINE_CROSS_COOLDOWN;
		s_cross_cooldown_start_ms = now;
		return 0u;
	}

	line_follow_cross_drive_left();
	return 1u;
}

static uint8_t line_follow_cross_try_enter(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
					 uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8)
{
	uint32_t now = HAL_GetTick();

	if (line_follow_is_cross_detect(x1, x2, x3, x4, x5, x6, x7, x8) == 0u) {
		s_cross_detect_start_ms = 0U;
		return 0u;
	}

	if (s_cross_detect_start_ms == 0U) {
		s_cross_detect_start_ms = now;
	}
	if ((uint32_t)(now - s_cross_detect_start_ms) < (uint32_t)LINE_FOLLOW_CROSS_CONFIRM_MS) {
		return 0u;
	}

	line_follow_cross_begin_left();
	line_follow_cross_drive_left();
	return 1u;
}
#endif /* LINE_FOLLOW_CROSS_LEFT_ENABLE */

static int8_t ir_line8_weighted_err(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4, uint8_t x5,
				    uint8_t x6, uint8_t x7, uint8_t x8)
{
	const uint8_t xs[8] = {x1, x2, x3, x4, x5, x6, x7, x8};
	int16_t sum = 0;

	for (uint8_t i = 0U; i < 8U; i++) {
		if (xs[i] == 0U) {
			sum += (int16_t)s_weights[i];
		}
	}
	return line_follow_clamp_err(sum);
}

#if !LINE_FOLLOW_SIMPLE_MODE && !LINE_FOLLOW_PID_TEST_MODE && !LINE_FOLLOW_MINIMAL_MODE
/** 与 CAR_drive 相同图案（无 delay_ms） */
static uint8_t line_follow_pattern_err(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
				       uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8,
				       int8_t *err_out)
{
	if (x1 == 0U && x2 == 0U && x3 == 0U && x4 == 0U && x5 == 0U && x6 == 1U && x7 == 1U && x8 == 1U) {
		*err_out = -15;
		return 1u;
	}
	if (x1 == 1U && x2 == 1U && x3 == 1U && x4 == 0U && x5 == 0U && x6 == 0U && x7 == 0U && x8 == 0U) {
		*err_out = 15;
		return 1u;
	}
#if !LINE_FOLLOW_CROSS_LEFT_ENABLE
	if (x1 == 0U && x2 == 0U && x7 == 0U && x8 == 0U) {
		*err_out = 0;
		return 1u;
	}
#endif
	if (x1 == 1U && x2 == 1U && x3 == 1U && x4 == 0U && x5 == 1U && x6 == 1U && x7 == 1U && x8 == 1U) {
		*err_out = -1;
		return 1u;
	}
	if (x1 == 1U && x2 == 1U && x3 == 0U && x4 == 0U && x5 == 1U && x6 == 1U && x7 == 1U && x8 == 1U) {
		*err_out = -2;
		return 1u;
	}
	if (x1 == 1U && x2 == 0U && x3 == 0U && x4 == 1U && x5 == 1U && x6 == 1U && x7 == 1U && x8 == 1U) {
		*err_out = -8;
		return 1u;
	}
	if (x1 == 0U && x2 == 1U && x3 == 1U && x4 == 1U && x5 == 1U && x6 == 1U && x7 == 1U && x8 == 1U) {
		*err_out = -10;
		return 1u;
	}
	if (x1 == 1U && x2 == 1U && x3 == 1U && x4 == 1U && x5 == 0U && x6 == 1U && x7 == 1U && x8 == 1U) {
		*err_out = 1;
		return 1u;
	}
	if (x1 == 1U && x2 == 1U && x3 == 1U && x4 == 1U && x5 == 0U && x6 == 0U && x7 == 1U && x8 == 1U) {
		*err_out = 2;
		return 1u;
	}
	if (x1 == 1U && x2 == 1U && x3 == 1U && x4 == 1U && x5 == 1U && x6 == 0U && x7 == 0U && x8 == 1U) {
		*err_out = 8;
		return 1u;
	}
	if (x1 == 1U && x2 == 1U && x3 == 1U && x4 == 1U && x5 == 1U && x6 == 1U && x7 == 1U && x8 == 0U) {
		*err_out = 10;
		return 1u;
	}
	if (x1 == 1U && x2 == 1U && x3 == 1U && x4 == 0U && x5 == 0U && x6 == 1U && x7 == 1U && x8 == 1U) {
		*err_out = 0;
		return 1u;
	}
	return 0u;
}

static int8_t line_follow_soft_deadband(int8_t err)
{
	int8_t ae = line_follow_abs8(err);

#if LINE_FOLLOW_STRAIGHT_ERR_DEADBAND > 0
	if (ae <= (int8_t)LINE_FOLLOW_STRAIGHT_ERR_DEADBAND) {
		return 0;
	}
#endif
	if (ae <= (int8_t)LINE_FOLLOW_STRAIGHT_ERR_MAX) {
		int8_t span = (int8_t)(LINE_FOLLOW_STRAIGHT_ERR_MAX - LINE_FOLLOW_STRAIGHT_ERR_DEADBAND);

		if (span > 0) {
			int16_t num = (int16_t)err * (int16_t)(ae - LINE_FOLLOW_STRAIGHT_ERR_DEADBAND);

			return (int8_t)((num + (int16_t)(span / 2)) / (int16_t)span);
		}
	}
	return err;
}

static int16_t line_follow_slew_vz_straight(int16_t target, int8_t err)
{
	int16_t delta;
	int16_t slew_up;
	int16_t slew_dn;
	int8_t ae = line_follow_abs8(err);

	if (ae > (int8_t)LINE_FOLLOW_STRAIGHT_ERR_MAX
	    && !(s_ir_white_cnt >= 6U && ae <= (int8_t)LINE_FOLLOW_SHARP_VX_ERR_THRESH)) {
		slew_up = (int16_t)LINE_FOLLOW_TURN_VZ_SLEW;
		if (ae >= 12) {
			slew_up = (int16_t)(slew_up * 3);
		}
		slew_dn = slew_up;
	} else {
		slew_up = (int16_t)LINE_FOLLOW_STRAIGHT_VZ_SLEW;
		slew_dn = (int16_t)LINE_FOLLOW_STRAIGHT_VZ_SLEW_DOWN;
#if LINE_FOLLOW_STRAIGHT_VZ_ZERO_ERR > 0
		if (ae <= (int8_t)LINE_FOLLOW_STRAIGHT_VZ_ZERO_ERR) {
			target = 0;
			/* 171041：拿起后 err=0 仍 vz≈-181、spd=300 冲出直道 */
			if (line_follow_abs8(s_vz_smooth) > 20) {
				slew_dn = (int16_t)(slew_dn * 2);
			}
		} else {
			target = (int16_t)((target + s_vz_smooth) / 2);
		}
#else
		target = (int16_t)((target + s_vz_smooth) / 2);
#endif
	}

	delta = (int16_t)(target - s_vz_smooth);
	if (delta > slew_up) {
		delta = slew_up;
	} else if (delta < -slew_dn) {
		delta = -slew_dn;
	}
	s_vz_smooth = (int16_t)(s_vz_smooth + delta);
	return s_vz_smooth;
}

static int16_t line_follow_cap_vz_straight(int16_t vz, int8_t err)
{
	int16_t lim = (int16_t)LINE_FOLLOW_STRAIGHT_VZ_MAX;
	int16_t v = vz;

	if (line_follow_is_straight_cruise() != 0u
	    && line_follow_abs8(err) <= (int8_t)LINE_FOLLOW_STRAIGHT_NOISE_ERR_MAX) {
		lim = (int16_t)LINE_FOLLOW_STRAIGHT_CRUISE_VZ_MAX;
	}
	if (line_follow_need_aggressive_turn() != 0u) {
		return v;
	}
	if (line_follow_abs8(err) > (int8_t)LINE_FOLLOW_STRAIGHT_ERR_MAX
	    && !(line_follow_is_straight_cruise() != 0u
		 && line_follow_abs8(err) <= (int8_t)LINE_FOLLOW_STRAIGHT_NOISE_ERR_MAX + 2)) {
		return v;
	}
	if (v > lim) {
		return lim;
	}
	if (v < -lim) {
		return (int16_t)(-lim);
	}
	return v;
}

/** 前进越快，允许的 |Vz| 越小（蛇形弯 spd=35 仍 vz=90 会冲成全白） */
static int16_t line_follow_scale_vz_lim_by_vx(int16_t lim)
{
	int16_t scaled;

	if (s_vx_smooth <= (int16_t)LINE_FOLLOW_EDGE_VZ_SPEED_BREAK) {
		return lim;
	}
	scaled = (int16_t)((int32_t)lim * (int32_t)LINE_FOLLOW_EDGE_VZ_SPEED_BREAK
			   / (int32_t)s_vx_smooth);
	if (s_vx_smooth < 30) {
		if (scaled > 50) {
			scaled = 50;
		}
	} else if (scaled < 32) {
		scaled = 32;
	}
	return scaled;
}

static int16_t line_follow_cap_vz_curve(int16_t vz, int8_t err)
{
	int8_t ae = line_follow_abs8(err);
	int16_t lim;
	int16_t v = vz;

	if (ae < 5) {
		if (line_follow_need_aggressive_turn() == 0u) {
			return v;
		}
		lim = (int16_t)LINE_FOLLOW_CURVE_ENTRY_VZ_MAX;
		if (v > lim) {
			return lim;
		}
		if (v < -lim) {
			return (int16_t)(-lim);
		}
		return v;
	}
	if (ae >= (int8_t)LINE_FOLLOW_SHARP_ERR_THRESH) {
		lim = (int16_t)LINE_FOLLOW_SHARP_VZ_MAX;
	} else {
		lim = (int16_t)LINE_FOLLOW_CURVE_VZ_CAP;
	}
	lim = line_follow_scale_vz_lim_by_vx(lim);
	/* 居中巡线也约 6 路白；黑线≤2 路时视为入弯，不按近全白限 Vz */
	if (s_ir_black_cnt >= 3U
	    && s_ir_white_cnt >= (uint8_t)LINE_FOLLOW_NEAR_WHITE_MID_MIN
	    && s_ir_white_cnt < (uint8_t)LINE_FOLLOW_NEAR_WHITE_MIN) {
		int16_t mid_lim = (int16_t)LINE_FOLLOW_NEAR_WHITE_MID_VZ_MAX;

		if (s_vx_smooth > 28) {
			mid_lim = 52;
		}
		if (lim > mid_lim) {
			lim = mid_lim;
		}
	}
	if (s_ir_black_cnt >= 3U
	    && s_ir_white_cnt >= (uint8_t)LINE_FOLLOW_NEAR_WHITE_MIN) {
		int16_t near_lim = (int16_t)LINE_FOLLOW_NEAR_WHITE_VZ_MAX;

		if (lim > near_lim) {
			lim = near_lim;
		}
	}
	if (s_ir_white_cnt >= 7U) {
		if (lim > (int16_t)LINE_FOLLOW_EDGE_VZ_MAX) {
			lim = (int16_t)LINE_FOLLOW_EDGE_VZ_MAX;
		}
	}
	if (v > lim) {
		return lim;
	}
	if (v < -lim) {
		return (int16_t)(-lim);
	}
	return v;
}

#if !LINE_FOLLOW_SIMPLE_MODE && !LINE_FOLLOW_PID_TEST_MODE && !LINE_FOLLOW_MINIMAL_MODE
static int16_t line_follow_cap_lost_vz(int16_t vz)
{
	int16_t lim = (int16_t)LINE_FOLLOW_LOST_VZ_MAX;
	int16_t v = vz;

	if (s_ir_black_cnt != 0U) {
		return v;
	}
	if (v > lim) {
		return lim;
	}
	if (v < -lim) {
		return (int16_t)(-lim);
	}
	return v;
}
#endif

/** 174610：11100000 err=15 但 black=4 未走 curve_floor→vz≈10 仍冲出 */
static int16_t line_follow_floor_vz_sharp_bias(int16_t vz, int8_t err)
{
	int8_t ae = line_follow_abs8(err);
	int16_t floor_v;

	if (s_ir_black_cnt == 0U || ae < 8) {
		return vz;
	}
	floor_v = (int16_t)((int32_t)LINE_FOLLOW_CURVE_ENTRY_VZ_MAX * (int32_t)ae / 12);
	if (floor_v < 55) {
		floor_v = 55;
	}
	if (floor_v > (int16_t)LINE_FOLLOW_VZ_MAX) {
		floor_v = (int16_t)LINE_FOLLOW_VZ_MAX;
	}
	if (vz > 0 && vz < floor_v) {
		return floor_v;
	}
	if (vz < 0 && vz > -floor_v) {
		return (int16_t)(-floor_v);
	}
	return vz;
}

/** 弯口：黑线少且 |err|≥3 时保证最小转向，防止 153548 入弯 vz≈6~17 */
static int16_t line_follow_floor_vz_curve_entry(int16_t vz, int8_t err)
{
	int16_t floor_v;

	if (line_follow_abs8(err) < 3) {
		return vz;
	}
	if (line_follow_need_aggressive_turn() == 0u) {
		if (line_follow_abs8(err) < (int8_t)LINE_FOLLOW_CURVE_FLOOR_ERR_THRESH
		    || s_ir_black_cnt > (uint8_t)LINE_FOLLOW_CURVE_FLOOR_BLACK_MAX) {
			return vz;
		}
	}
	floor_v = (int16_t)((int32_t)LINE_FOLLOW_CURVE_ENTRY_VZ_MIN
			    * (int32_t)s_vx_smooth
			    / (int32_t)LINE_FOLLOW_SPEED);
	/* 低速勿强行大 Vz（spd=18 时 floor=28 曾致 L1=9） */
	if (s_vx_smooth <= 24) {
		int16_t low_cap = (int16_t)((int32_t)s_vx_smooth * 90 / 100);

		if (low_cap < 14) {
			low_cap = 14;
		}
		if (floor_v > low_cap) {
			floor_v = low_cap;
		}
	} else if (floor_v < 20) {
		floor_v = 20;
	}
	if (floor_v > (int16_t)LINE_FOLLOW_CURVE_ENTRY_VZ_MAX) {
		floor_v = (int16_t)LINE_FOLLOW_CURVE_ENTRY_VZ_MAX;
	}
	if (vz > 0 && vz < floor_v) {
		return floor_v;
	}
	if (vz < 0 && vz > -floor_v) {
		return (int16_t)(-floor_v);
	}
	return vz;
}

/** 偏差换向时削弱 Vz，减轻蛇形弯过冲回摆 */
static int16_t line_follow_damp_vz_on_flip(int16_t vz, int8_t err)
{
	int8_t sign = 0;

	if (err > 0) {
		sign = 1;
	} else if (err < 0) {
		sign = -1;
	}
	if (s_err_sign_last != 0 && sign != 0 && sign != s_err_sign_last
	    && line_follow_abs8(err) >= 6) {
		s_vz_smooth = (int16_t)(s_vz_smooth / 3);
		if (vz > 48) {
			vz = 48;
		} else if (vz < -48) {
			vz = -48;
		}
	}
	s_err_sign_last = sign;
	return vz;
}

/** 入弯预判：线偏一侧（|werr|大）时先压 spd；弯中禁止因 err 变小而加速 */
static int16_t line_follow_apply_approach_vx(int16_t vx, int8_t err, int8_t werr)
{
	int8_t aw = line_follow_abs8(werr);
	int16_t cap = vx;

	if (line_follow_abs8(err) >= 8) {
		return vx;
	}

	if (line_follow_wants_full_straight_speed() != 0u) {
		s_curve_decel_latch = 0u;
		if (vx > (int16_t)LINE_FOLLOW_SPEED) {
			vx = (int16_t)LINE_FOLLOW_SPEED;
		}
		return vx;
	}

	if (aw >= (int8_t)LINE_FOLLOW_APPROACH_WERR_THRESH) {
		cap = (int16_t)LINE_FOLLOW_APPROACH_SPEED_TIGHT;
	} else if (s_ir_black_cnt <= 2U && aw >= 3) {
		cap = (int16_t)LINE_FOLLOW_APPROACH_SPEED_TIGHT;
	} else if (s_ir_black_cnt <= (uint8_t)LINE_FOLLOW_APPROACH_BLACK_MAX
		   && aw >= 6
		   && line_follow_abs8(err) > (int8_t)LINE_FOLLOW_STRAIGHT_FULLSPD_ERR_MAX) {
		cap = (int16_t)LINE_FOLLOW_APPROACH_SPEED_TIGHT;
	} else if (s_ir_black_cnt <= 2U
		   && aw >= (int8_t)LINE_FOLLOW_APPROACH_PREWERR_THRESH
		   && vx > (int16_t)LINE_FOLLOW_APPROACH_PREWERR_VX_MIN) {
		cap = (int16_t)LINE_FOLLOW_APPROACH_SPEED_MILD;
	}

	if (line_follow_abs8(err) > (int8_t)LINE_FOLLOW_STRAIGHT_FULLSPD_ERR_MAX
	    && line_follow_is_straight_cruise() == 0u
	    && ((line_follow_abs8(err) >= (int8_t)LINE_FOLLOW_SHARP_ERR_THRESH)
		|| s_ir_white_cnt >= (uint8_t)LINE_FOLLOW_CURVE_NO_ACCEL_WHITE
		|| (s_ir_white_cnt >= 7U && s_ir_black_cnt == 0U))) {
		s_curve_decel_latch = 1u;
	}

	if (s_curve_decel_latch != 0u) {
		if (cap > vx) {
			cap = vx;
		}
		if (line_follow_wants_full_straight_speed() == 0u
		    && (s_ir_white_cnt >= (uint8_t)LINE_FOLLOW_CURVE_NO_ACCEL_WHITE
			|| s_ir_black_cnt <= 2U)
		    && cap > s_vx_smooth) {
			cap = s_vx_smooth;
		} else if (cap > s_vx_smooth + (int16_t)LINE_FOLLOW_VX_SLEW_UP) {
			cap = (int16_t)(s_vx_smooth + (int16_t)LINE_FOLLOW_VX_SLEW_UP);
		} else if (cap > s_vx_smooth + (int16_t)LINE_FOLLOW_VX_SLEW_DOWN) {
			cap = (int16_t)(s_vx_smooth + (int16_t)LINE_FOLLOW_VX_SLEW_DOWN);
		}
	}

	if (vx > cap) {
		vx = cap;
	}

	if (s_curve_decel_latch != 0u
	    && (line_follow_ready_for_cruise() != 0u
		|| line_follow_ready_to_release_latch() != 0u)) {
		s_curve_decel_latch = 0u;
	}

	if (line_follow_ready_for_cruise() == 0u) {
		int16_t cruise_cap;

		if (line_follow_abs8(err) == 0) {
			cruise_cap = (int16_t)LINE_FOLLOW_SPEED;
		} else {
			cruise_cap = (int16_t)((LINE_FOLLOW_SPEED * LINE_FOLLOW_CRUISE_VX_PCT) / 100);
			if (cruise_cap > (int16_t)LINE_FOLLOW_APPROACH_SPEED_MILD) {
				cruise_cap = (int16_t)LINE_FOLLOW_APPROACH_SPEED_MILD;
			}
		}
		if (vx > cruise_cap) {
			vx = cruise_cap;
		}
	}

	return vx;
}

static int16_t line_follow_base_speed(int16_t speed_nominal, int8_t err)
{
	int8_t ae = line_follow_abs8(err);
	int16_t vx;

	if (s_ir_black_cnt == 0U && speed_nominal == (int16_t)LINE_FOLLOW_LOST_SPEED) {
		return speed_nominal;
	}

	vx = line_follow_speed_for_err(speed_nominal, err);

	if (ae >= (int8_t)LINE_FOLLOW_SHARP_VX_ERR_THRESH
	    && s_ir_black_cnt <= (uint8_t)LINE_FOLLOW_CURVE_FLOOR_BLACK_MAX) {
		int16_t vx_cap =
			(int16_t)((speed_nominal * (int16_t)LINE_FOLLOW_SHARP_SPEED_PCT) / 100);

		if (vx > vx_cap) {
			vx = vx_cap;
		}
	}
	if (ae >= (int8_t)LINE_FOLLOW_SHARP_HI_ERR_THRESH && s_ir_black_cnt >= 1U) {
		int16_t vx_hi = (int16_t)((speed_nominal
					   * (int16_t)LINE_FOLLOW_SHARP_HI_SPEED_PCT)
					  / 100);

		if (vx > vx_hi) {
			vx = vx_hi;
		}
	}
	return line_follow_apply_approach_vx(vx, err, s_last_werr);
}

static int16_t line_follow_cap_vz_until_braked(int16_t vz, int8_t err)
{
	int16_t lim = (int16_t)LINE_FOLLOW_FAST_TURN_VZ_MAX;
	int16_t v = vz;

	if (line_follow_abs8(err) < 5) {
		return v;
	}
	/* 165826/170256：|err|≥10 且 vx 仍高时须限 Vz */
	if (line_follow_abs8(err) >= (int8_t)LINE_FOLLOW_SHARP_HI_ERR_THRESH) {
		lim = line_follow_scale_vz_lim_by_vx(lim);
		if (v > lim) {
			return lim;
		}
		if (v < -lim) {
			return (int16_t)(-lim);
		}
		return v;
	}
	if (s_vx_smooth <= (int16_t)LINE_FOLLOW_FAST_TURN_VX_MAX
	    || s_ir_black_cnt >= 5U) {
		return v;
	}
	if (v > lim) {
		return lim;
	}
	if (v < -lim) {
		return (int16_t)(-lim);
	}
	return v;
}
#endif /* !LINE_FOLLOW_SIMPLE_MODE */

#if LINE_FOLLOW_SIMPLE_MODE || LINE_FOLLOW_PID_TEST_MODE || LINE_FOLLOW_MINIMAL_MODE
static int8_t line_follow_simple_deadband(int8_t err)
{
#if LINE_FOLLOW_STRAIGHT_ERR_DEADBAND > 0
	if (line_follow_abs8(err) <= (int8_t)LINE_FOLLOW_STRAIGHT_ERR_DEADBAND) {
		return 0;
	}
#endif
	return err;
}

static int16_t line_follow_slew_vz_simple(int16_t goal)
{
	int16_t delta = (int16_t)(goal - s_vz_smooth);
	int16_t step_up = (int16_t)LINE_FOLLOW_VZ_SLEW_STEP;
#if LINE_FOLLOW_PID_TEST_MODE
	int16_t step_dn = (int16_t)LINE_FOLLOW_VZ_SLEW_DOWN_STEP;
#elif LINE_FOLLOW_MINIMAL_MODE
	int16_t step_dn = (int16_t)LINE_FOLLOW_VZ_SLEW_DOWN;
#else
	int16_t step_dn = step_up;
#endif

	if (delta > step_up) {
		delta = step_up;
	} else if (delta < (int16_t)(-step_dn)) {
		delta = (int16_t)(-step_dn);
	}
	s_vz_smooth = (int16_t)(s_vz_smooth + delta);
	return s_vz_smooth;
}

#if LINE_FOLLOW_PID_TEST_MODE
static int8_t line_follow_pid_test_blend_err(int8_t werr, int8_t filt_err)
{
	if (line_follow_abs8(werr) >= (int8_t)LINE_FOLLOW_PID_TEST_RAW_WERR_THRESH) {
		return werr;
	}
	return filt_err;
}

static int16_t line_follow_pid_test_floor_vz(int16_t vz, int8_t err_ctrl)
{
	int8_t ae = line_follow_abs8(err_ctrl);
	int16_t min_v = (int16_t)LINE_FOLLOW_PID_TEST_VZ_MIN;

	if (ae < (int8_t)LINE_FOLLOW_PID_TEST_RAW_WERR_THRESH) {
		return vz;
	}
	if (vz > 0 && vz < min_v) {
		return min_v;
	}
	if (vz < 0 && vz > -min_v) {
		return (int16_t)(-min_v);
	}
	return vz;
}

static int8_t line_follow_pid_test_sharp_err(int8_t err, uint8_t black_cnt, int8_t werr)
{
	int8_t aw = line_follow_abs8(werr);
	int16_t boosted;

	if (black_cnt > (uint8_t)LINE_FOLLOW_PID_TEST_SHARP_BLACK_MAX) {
		return err;
	}
	if (aw < 4) {
		return err;
	}
	boosted = (int16_t)aw + (int16_t)LINE_FOLLOW_PID_TEST_SHARP_ERR_BOOST;
	if (boosted > 14) {
		boosted = 14;
	}
	if (werr < 0) {
		return line_follow_clamp_err(-boosted);
	}
	return line_follow_clamp_err(boosted);
}

static int16_t line_follow_pid_test_cap_white_vz(int16_t vz)
{
	int16_t lim = (int16_t)LINE_FOLLOW_PID_TEST_WHITE_VZ_MAX;

	if (s_all_white_cnt == 0U || s_all_white_cnt >= LINE_FOLLOW_LOST_WHITE_FRAMES) {
		return vz;
	}
	if (vz > lim) {
		return lim;
	}
	if (vz < -lim) {
		return (int16_t)(-lim);
	}
	return vz;
}
#endif
#endif

#if LINE_FOLLOW_MINIMAL_MODE

typedef enum {
	MIN_ST_TRACK = 0,
	MIN_ST_TURN = 1,
	MIN_ST_LOST = 2,
} line_min_state_t;

static line_min_state_t s_min_state;
static int8_t s_min_werr_filt;
static uint8_t s_min_lost_white;

static float PID_IR_Calc_minimal(int8_t actual_value)
{
	float out;
	float kp;
	float kd;
	float d_term;
	int8_t error;
	int8_t ae;

	error = actual_value;
	ae = line_follow_abs8(error);
	kp = (float)IRTRACK_TURN_KP;
	kd = (float)IRTRACK_TURN_KD;

	if (ae <= (int8_t)LINE_FOLLOW_STRAIGHT_ERR_MAX) {
		kp = kp * (float)LINE_FOLLOW_STRAIGHT_KP_PCT / 100.0f;
		kd = kd * (float)LINE_FOLLOW_STRAIGHT_KD_PCT / 100.0f;
	}

	if (IRTRACK_TURN_KI != 0) {
		s_pid_integral += (float)error;
		if (s_pid_integral > IRTRACK_I_MAX) {
			s_pid_integral = IRTRACK_I_MAX;
		} else if (s_pid_integral < -IRTRACK_I_MAX) {
			s_pid_integral = -IRTRACK_I_MAX;
		}
	}

	d_term = (float)(error - s_pid_error_last) * kd;
	if (ae <= (int8_t)LINE_FOLLOW_STRAIGHT_ERR_MAX) {
		if (d_term > (float)LINE_FOLLOW_STRAIGHT_D_MAX) {
			d_term = (float)LINE_FOLLOW_STRAIGHT_D_MAX;
		} else if (d_term < -(float)LINE_FOLLOW_STRAIGHT_D_MAX) {
			d_term = -(float)LINE_FOLLOW_STRAIGHT_D_MAX;
		}
	}

	out = (float)error * kp + (float)IRTRACK_TURN_KI * s_pid_integral + d_term;
	s_pid_error_last = error;
	return out;
}

static int16_t line_follow_minimal_slew_vx(int16_t target)
{
	int16_t delta = (int16_t)(target - s_vx_smooth);
	int16_t up = (int16_t)LINE_FOLLOW_VX_SLEW_UP;
	int16_t dn = (int16_t)LINE_FOLLOW_VX_SLEW_DOWN;

	if (delta > up) {
		delta = up;
	} else if (delta < -dn) {
		delta = (int16_t)(-dn);
	}
	s_vx_smooth = (int16_t)(s_vx_smooth + delta);
	return s_vx_smooth;
}

static int16_t line_follow_minimal_cap_vz_lim(int16_t vz, int16_t lim)
{
	if (lim <= 0) {
		return vz;
	}
	if (vz > lim) {
		return lim;
	}
	if (vz < -lim) {
		return (int16_t)(-lim);
	}
	return vz;
}

static void line_follow_minimal_tick(int8_t err, int16_t vx_goal, int16_t vz_lim)
{
	int16_t vz;
	int8_t err_ctrl;
	int16_t vz_abs;

	err_ctrl = line_follow_simple_deadband(err);
	s_last_err = err;
	line_follow_minimal_slew_vx(vx_goal);
	s_last_speed = s_vx_smooth;

	vz = line_follow_clamp_vz((int)PID_IR_Calc_minimal(err_ctrl));
	vz = line_follow_minimal_cap_vz_lim(vz, vz_lim);
	line_follow_slew_vz_simple(vz);
	s_last_vz = line_follow_apply_steer_sign(s_vz_smooth);

	vz_abs = s_last_vz;
	if (vz_abs < 0) {
		vz_abs = (int16_t)(-vz_abs);
	}
#if !MOTION_INNER_NO_REVERSE
	if (vz_abs >= (int16_t)LINE_FOLLOW_REVERSE_VZ_THRESH) {
		Motion_Car_SetAllowInnerReverse(1u);
	} else {
		Motion_Car_SetAllowInnerReverse(0u);
	}
#endif
	Motion_Car_Control(s_vx_smooth, 0, s_last_vz);
}

static void line_follow_minimal_walking(void)
{
	uint8_t x1 = IR_Line8_Value[0];
	uint8_t x2 = IR_Line8_Value[1];
	uint8_t x3 = IR_Line8_Value[2];
	uint8_t x4 = IR_Line8_Value[3];
	uint8_t x5 = IR_Line8_Value[4];
	uint8_t x6 = IR_Line8_Value[5];
	uint8_t x7 = IR_Line8_Value[6];
	uint8_t x8 = IR_Line8_Value[7];
	uint8_t ir_new = IR_Line8_FrameReady;
	uint8_t white_cnt;
	uint8_t black_cnt;
	int8_t err;
	int16_t vx;
	int16_t vz_lim;

	white_cnt = ir_line8_white_count(x1, x2, x3, x4, x5, x6, x7, x8);
	black_cnt = (uint8_t)(IR_LINE8_COUNT - white_cnt);
	s_ir_white_cnt = white_cnt;
	s_ir_black_cnt = black_cnt;

	if (ir_new != 0U) {
		int8_t werr = ir_line8_weighted_err(x1, x2, x3, x4, x5, x6, x7, x8);

		IR_Line8_ClearFrameFlag();
		s_last_werr = werr;
		s_min_werr_filt = line_follow_clamp_err(
			((int16_t)s_min_werr_filt * (int16_t)LINE_FOLLOW_MINIMAL_WERR_FILT_PREV
			 + (int16_t)werr * (int16_t)LINE_FOLLOW_MINIMAL_WERR_FILT_NEW)
			/ (int16_t)LINE_FOLLOW_MINIMAL_WERR_FILT_DIV);
		if (black_cnt >= 1U) {
			s_lost_err = line_follow_clamp_err(s_min_werr_filt);
			if (s_lost_err == 0) {
				s_lost_err = (werr >= 0) ? 1 : -1;
			}
		}
	}

	if (IR_Line8_GetFrameCount() == 0U) {
		s_min_lost_white = 0U;
		err = 0;
		vx = (int16_t)LINE_FOLLOW_SPEED;
		vz_lim = (int16_t)LINE_FOLLOW_STRAIGHT_VZ_MAX;
		s_min_state = MIN_ST_TRACK;
		line_follow_minimal_tick(err, vx, vz_lim);
		return;
	}

	if (black_cnt == 0U) {
		s_min_lost_white++;
	} else {
		s_min_lost_white = 0U;
	}

	if (s_min_lost_white >= (uint8_t)LINE_FOLLOW_LOST_WHITE_FRAMES) {
		s_min_state = MIN_ST_LOST;
		if (s_lost_err == 0) {
			s_lost_err = (s_min_werr_filt != 0) ? line_follow_clamp_err(s_min_werr_filt) : 6;
		}
		err = s_lost_err;
		vx = (int16_t)LINE_FOLLOW_LOST_SPEED;
		vz_lim = (int16_t)LINE_FOLLOW_LOST_VZ_MAX;
		if (s_min_lost_white == (uint8_t)LINE_FOLLOW_LOST_WHITE_FRAMES) {
			PID_IR_Clear();
		}
		line_follow_minimal_tick(err, vx, vz_lim);
		return;
	}

	err = s_min_werr_filt;
	if (line_follow_abs8(err) >= (int8_t)LINE_FOLLOW_MINIMAL_WERR_TURN
	    && black_cnt <= (uint8_t)LINE_FOLLOW_MINIMAL_BLACK_TURN) {
		s_min_state = MIN_ST_TURN;
		vx = (int16_t)LINE_FOLLOW_TURN_SPEED;
		vz_lim = (int16_t)LINE_FOLLOW_TURN_VZ_MAX;
	} else {
		s_min_state = MIN_ST_TRACK;
		vx = (int16_t)LINE_FOLLOW_SPEED;
		vz_lim = (int16_t)LINE_FOLLOW_VZ_MAX;
		if (line_follow_abs8(err)
		    >= (int8_t)LINE_FOLLOW_MINIMAL_TRACK_SPEED_ERR_THRESH) {
			vx = (int16_t)LINE_FOLLOW_TURN_SPEED;
		}
		if (line_follow_abs8(err) <= (int8_t)LINE_FOLLOW_STRAIGHT_ERR_MAX) {
			vz_lim = (int16_t)LINE_FOLLOW_STRAIGHT_VZ_MAX;
		}
	}

	line_follow_minimal_tick(err, vx, vz_lim);
}

#endif /* LINE_FOLLOW_MINIMAL_MODE */

#if LINE_FOLLOW_SIMPLE_MODE
static int16_t line_follow_cap_vz_simple_context(int16_t vz)
{
	int16_t lim;
	int16_t v = vz;

	if (s_white_hold_active != 0u) {
		lim = (int16_t)LINE_FOLLOW_WHITE_HOLD_VZ_MAX;
	} else if (s_ir_white_cnt >= (uint8_t)LINE_FOLLOW_NEAR_WHITE_MIN) {
		lim = (int16_t)LINE_FOLLOW_NEAR_WHITE_VZ_MAX;
	} else {
		return v;
	}
	if (v > lim) {
		return lim;
	}
	if (v < -lim) {
		return (int16_t)(-lim);
	}
	return v;
}
#endif

/**
 * @param control_step 1=新 IR 帧，更新 PID 与 Vx/Vz 斜坡；0=仅保持上次轮速输出
 */
static void line_follow_tick(int8_t err, int16_t speed_nominal, uint8_t control_step)
{
	int16_t vz_abs;

#if LINE_FOLLOW_PID_TEST_MODE
	(void)speed_nominal;
	s_vx_smooth = (int16_t)LINE_FOLLOW_SPEED;
	s_last_speed = s_vx_smooth;

	if (control_step != 0u) {
		int16_t vz;
		int8_t err_ctrl;

		err_ctrl = line_follow_simple_deadband(err);
		s_last_err = err;
		vz = line_follow_clamp_vz((int)PID_IR_Calc(err_ctrl));
#if LINE_FOLLOW_PID_TEST_MODE
		vz = line_follow_pid_test_floor_vz(vz, err_ctrl);
		vz = line_follow_pid_test_cap_white_vz(vz);
#endif
		line_follow_slew_vz_simple(vz);
		s_last_vz = line_follow_apply_steer_sign(s_vz_smooth);

		vz_abs = s_last_vz;
		if (vz_abs < 0) {
			vz_abs = (int16_t)(-vz_abs);
		}
#if !MOTION_INNER_NO_REVERSE
		if (vz_abs >= (int16_t)LINE_FOLLOW_REVERSE_VZ_THRESH) {
			Motion_Car_SetAllowInnerReverse(1u);
		} else {
			Motion_Car_SetAllowInnerReverse(0u);
		}
#endif
	}

	Motion_Car_Control(s_vx_smooth, 0, s_last_vz);
#elif LINE_FOLLOW_MINIMAL_MODE
	(void)err;
	(void)speed_nominal;
	(void)control_step;
	(void)vz_abs;
#elif LINE_FOLLOW_SIMPLE_MODE
	(void)speed_nominal;
	/* 每次主循环都写死 vx，不依赖 IR 新帧，避免 spd 台阶与轮速目标间断 */
	s_vx_smooth = (int16_t)LINE_FOLLOW_SPEED;
	s_last_speed = s_vx_smooth;

	if (control_step != 0u) {
		int16_t vz;
		int8_t err_ctrl;

		err_ctrl = line_follow_simple_deadband(err);
		s_last_err = err;
		vz = line_follow_clamp_vz((int)PID_IR_Calc(err_ctrl));
		vz = line_follow_cap_vz_simple_context(vz);
		line_follow_slew_vz_simple(vz);
		s_last_vz = line_follow_apply_steer_sign(s_vz_smooth);

		vz_abs = s_last_vz;
		if (vz_abs < 0) {
			vz_abs = (int16_t)(-vz_abs);
		}
#if !MOTION_INNER_NO_REVERSE
		if (vz_abs >= (int16_t)LINE_FOLLOW_REVERSE_VZ_THRESH) {
			Motion_Car_SetAllowInnerReverse(1u);
		} else {
			Motion_Car_SetAllowInnerReverse(0u);
		}
#endif
	}

	Motion_Car_Control(s_vx_smooth, 0, s_last_vz);
#else
	if (control_step != 0u) {
		int16_t vx_goal;
		int16_t vx;
		int16_t vz;
		int8_t err_ctrl;
		s_last_err = err;
		err_ctrl = line_follow_soft_deadband(err);
		if (line_follow_wants_full_straight_speed() != 0u) {
			err_ctrl = 0;
			if (line_follow_abs8(s_vz_smooth) > (int16_t)LINE_FOLLOW_STRAIGHT_CRUISE_VZ_MAX) {
				s_vz_smooth = (int16_t)(s_vz_smooth / 2);
			}
		}
		vx_goal = line_follow_base_speed(speed_nominal, err_ctrl);
		vx = line_follow_slew_vx(vx_goal, err_ctrl);
		s_last_speed = vx;
		vz = line_follow_clamp_vz((int)PID_IR_Calc(err_ctrl));
		vz = line_follow_cap_vz_straight(vz, err_ctrl);
		vz = line_follow_cap_vz_curve(vz, err_ctrl);
		vz = line_follow_floor_vz_curve_entry(vz, err_ctrl);
		vz = line_follow_floor_vz_sharp_bias(vz, err_ctrl);
		vz = line_follow_cap_vz_until_braked(vz, err_ctrl);
		vz = line_follow_damp_vz_on_flip(vz, err);
		vz = line_follow_slew_vz_straight(vz, err_ctrl);
		if (s_white_hold_active != 0u) {
			int16_t lim = (int16_t)LINE_FOLLOW_WHITE_HOLD_VZ_MAX;

			if (s_vz_smooth > lim) {
				s_vz_smooth = lim;
			} else if (s_vz_smooth < -lim) {
				s_vz_smooth = (int16_t)(-lim);
			}
			vz = s_vz_smooth;
		}
		vz = line_follow_cap_lost_vz(vz);
		s_last_vz = line_follow_apply_steer_sign(vz);

		vz_abs = s_last_vz;
		if (vz_abs < 0) {
			vz_abs = (int16_t)(-vz_abs);
		}
#if !MOTION_INNER_NO_REVERSE
		if (vz_abs >= (int16_t)LINE_FOLLOW_REVERSE_VZ_THRESH) {
			Motion_Car_SetAllowInnerReverse(1u);
		} else {
			Motion_Car_SetAllowInnerReverse(0u);
		}
#endif
	}

	Motion_Car_Control(s_vx_smooth, 0, s_last_vz);
#endif
}

void LineWalking(void)
{
#if LINE_FOLLOW_MINIMAL_MODE
	line_follow_minimal_walking();
	return;
#else
	uint8_t x1 = IR_Line8_Value[0];
	uint8_t x2 = IR_Line8_Value[1];
	uint8_t x3 = IR_Line8_Value[2];
	uint8_t x4 = IR_Line8_Value[3];
	uint8_t x5 = IR_Line8_Value[4];
	uint8_t x6 = IR_Line8_Value[5];
	uint8_t x7 = IR_Line8_Value[6];
	uint8_t x8 = IR_Line8_Value[7];
	int8_t err;

#if LINE_FOLLOW_CROSS_LEFT_ENABLE
	if (s_cross_state == LINE_CROSS_LEFT_TURN) {
		if (line_follow_cross_left_step(x1, x2, x3, x4, x5, x6, x7, x8) != 0u) {
			return;
		}
	} else if (s_cross_state == LINE_CROSS_COOLDOWN) {
		if ((uint32_t)(HAL_GetTick() - s_cross_cooldown_start_ms)
		    < (uint32_t)LINE_FOLLOW_CROSS_COOLDOWN_MS) {
			/* 冷却期内继续普通巡线，但不再触发十字左转 */
		} else {
			s_cross_state = LINE_CROSS_IDLE;
		}
	}

	if (s_cross_state == LINE_CROSS_IDLE) {
		if (line_follow_cross_try_enter(x1, x2, x3, x4, x5, x6, x7, x8) != 0u) {
			return;
		}
	}
#endif

	{
		uint8_t ir_early = IR_Line8_FrameReady;
		uint8_t white_early = ir_line8_white_count(x1, x2, x3, x4, x5, x6, x7, x8);
		uint8_t black_early = (uint8_t)(IR_LINE8_COUNT - white_early);

		s_ir_white_cnt = white_early;
		s_ir_black_cnt = black_early;

		/* 174610：全白立即 LOST(240)，勿 white_hold→spd=91；不要求 IR 新帧 */
		if (black_early == 0U) {
			s_all_white_cnt++;
			if (s_lost_err == 0) {
				if (s_last_werr != 0) {
					s_lost_err = line_follow_clamp_err(s_last_werr);
				} else if (s_last_err != 0) {
					s_lost_err = line_follow_clamp_err(s_last_err);
				} else {
					s_lost_err = 8;
				}
			}
#if !LINE_FOLLOW_SIMPLE_MODE && !LINE_FOLLOW_PID_TEST_MODE && !LINE_FOLLOW_MINIMAL_MODE
			s_curve_decel_latch = 0u;
#endif
			PID_IR_Clear();
			if (ir_early != 0U) {
				IR_Line8_ClearFrameFlag();
			}
			line_follow_tick(s_lost_err, (int16_t)LINE_FOLLOW_LOST_SPEED, 1u);
			return;
		}
	}

	if (ir_line8_all_white(IR_Line8_Value) != 0u) {
		int8_t hold_err;
		int16_t hold_spd;
		uint8_t straight_glitch = 0u;

		/* 172326：直道偶发 11111111 勿进 hold（否则 spd 锁死在 180） */
		if (s_prev_black_cnt >= 1U
		    && line_follow_abs8(s_last_err)
			       <= (int8_t)LINE_FOLLOW_STRAIGHT_FULLSPD_ERR_MAX) {
			int16_t vz_abs = s_vz_smooth;

			if (vz_abs < 0) {
				vz_abs = (int16_t)(-vz_abs);
			}
			if (vz_abs <= (int16_t)LINE_FOLLOW_STRAIGHT_FULLSPD_VZ_MAX) {
				straight_glitch = 1u;
			}
		}
		if (straight_glitch != 0u) {
			s_all_white_cnt = 0U;
		} else {
			s_all_white_cnt++;
			s_white_hold_active = 1u;
#if !LINE_FOLLOW_SIMPLE_MODE && !LINE_FOLLOW_PID_TEST_MODE && !LINE_FOLLOW_MINIMAL_MODE
			s_curve_decel_latch = 1u;
#endif
		}
		hold_err = s_last_err;
		if (hold_err == 0) {
			hold_err = (s_lost_err != 0) ? s_lost_err
			    : ((s_last_werr != 0) ? s_last_werr : 8);
		}
#if LINE_FOLLOW_PID_TEST_MODE || LINE_FOLLOW_SIMPLE_MODE
		hold_spd = (int16_t)LINE_FOLLOW_SPEED;
#if LINE_FOLLOW_SIMPLE_MODE
		if (s_all_white_cnt > 1U && hold_err != 0) {
			hold_err = (int8_t)((int16_t)hold_err * 2 / 3);
		}
#endif
#else
		hold_spd = s_last_speed;
		if (hold_spd > (int16_t)LINE_FOLLOW_APPROACH_SPEED_TIGHT) {
			hold_spd = (int16_t)LINE_FOLLOW_APPROACH_SPEED_TIGHT;
		}

		if (s_all_white_cnt < LINE_FOLLOW_LOST_WHITE_FRAMES) {
			if (hold_spd < (int16_t)LINE_FOLLOW_APPROACH_SPEED_TIGHT) {
				hold_spd = (int16_t)LINE_FOLLOW_APPROACH_SPEED_TIGHT;
			}
		}
#endif
		if (straight_glitch == 0u) {
			if (s_all_white_cnt < LINE_FOLLOW_LOST_WHITE_FRAMES) {
				if (line_follow_abs8(hold_err)
				    <= (int8_t)LINE_FOLLOW_STRAIGHT_FULLSPD_ERR_MAX) {
					hold_spd = (int16_t)LINE_FOLLOW_SPEED;
				}
				line_follow_tick(hold_err, hold_spd, IR_Line8_FrameReady);
				s_white_hold_active = 0u;
				return;
			}

			PID_IR_Clear();
			if (s_lost_err == 0) {
				s_lost_err = s_last_err;
				if (s_lost_err == 0) {
					s_lost_err = 8;
				}
			}
			s_white_hold_active = 0u;
			line_follow_tick(s_lost_err, (int16_t)LINE_FOLLOW_LOST_SPEED, 1u);
			return;
		}
	}

	s_all_white_cnt = 0U;
	s_lost_err = 0;
	s_white_hold_active = 0u;

	{
#if LINE_FOLLOW_PID_TEST_MODE
		static int8_t s_pid_test_err;
#endif
		static int8_t s_track_err;
#if !LINE_FOLLOW_SIMPLE_MODE && !LINE_FOLLOW_PID_TEST_MODE && !LINE_FOLLOW_MINIMAL_MODE
		static int8_t s_line_err;
#endif
		uint8_t ir_new = IR_Line8_FrameReady;
		uint8_t white_cnt;
		uint8_t black_cnt;

		white_cnt = ir_line8_white_count(x1, x2, x3, x4, x5, x6, x7, x8);
		black_cnt = (uint8_t)(IR_LINE8_COUNT - white_cnt);
		s_ir_white_cnt = white_cnt;
		s_ir_black_cnt = black_cnt;

		if (ir_new != 0U) {
			int8_t werr;

			IR_Line8_ClearFrameFlag();
			werr = ir_line8_weighted_err(x1, x2, x3, x4, x5, x6, x7, x8);
			s_last_werr = werr;
#if LINE_FOLLOW_PID_TEST_MODE
			{
				int8_t filt;

				filt = line_follow_clamp_err(
					((int16_t)s_pid_test_err + (int16_t)werr) / 2);
				s_pid_test_err = line_follow_pid_test_blend_err(werr, filt);
				s_pid_test_err = line_follow_pid_test_sharp_err(
					s_pid_test_err, black_cnt, werr);
			}
#elif LINE_FOLLOW_SIMPLE_MODE
			if (white_cnt >= (uint8_t)LINE_FOLLOW_NEAR_WHITE_MIN) {
				s_track_err = line_follow_clamp_err((int16_t)s_track_err / 2);
			} else {
				s_track_err = line_follow_clamp_err(
					((int16_t)s_track_err * 3 + (int16_t)werr) / 4);
			}
#else
			{
				int8_t aw;
				int8_t pattern_err;
				uint8_t use_pattern = line_follow_pattern_err(x1, x2, x3, x4, x5, x6,
									      x7, x8, &pattern_err);

				aw = line_follow_abs8(werr);
				if (aw >= 5) {
					s_track_err = werr;
				} else if (aw <= 2) {
					s_track_err = line_follow_clamp_err(
						((int16_t)s_track_err * 15 + (int16_t)werr) / 16);
				} else if (aw <= 3) {
					s_track_err = line_follow_clamp_err(
						((int16_t)s_track_err * 7 + (int16_t)werr) / 8);
				} else {
					s_track_err = line_follow_clamp_err(
						((int16_t)s_track_err * 3 + (int16_t)werr) / 4);
				}

				if (use_pattern != 0u && line_follow_abs8(pattern_err) <= 3
				    && aw <= (int8_t)LINE_FOLLOW_STRAIGHT_ERR_MAX) {
					s_line_err = s_track_err;
				} else if (use_pattern != 0u
					   && line_follow_abs8(pattern_err) >= 8
					   && !(white_cnt >= (uint8_t)LINE_FOLLOW_STRAIGHT_CRUISE_WHITE_MIN
						&& black_cnt <= (uint8_t)LINE_FOLLOW_STRAIGHT_CRUISE_BLACK_MAX)) {
					s_line_err = line_follow_clamp_err(
						((int16_t)pattern_err + (int16_t)werr) / 2);
				} else if (use_pattern != 0u && aw <= 3) {
					s_line_err = s_track_err;
				} else if (use_pattern != 0u) {
					s_line_err = pattern_err;
				} else {
					s_line_err = s_track_err;
				}

				if (line_follow_abs8(s_line_err) <= 2 && aw <= 3) {
					s_line_err = s_track_err;
				}
				if (aw >= (int8_t)LINE_FOLLOW_APPROACH_WERR_THRESH) {
					s_line_err = line_follow_clamp_err(
						((int16_t)werr * 3) / 2);
				} else if (black_cnt <= (uint8_t)LINE_FOLLOW_APPROACH_BLACK_MAX
					   && aw >= 3) {
					s_line_err = line_follow_clamp_err(
						((int16_t)werr * 5) / 4);
				}
				/* 172916：10000001 等贴边单点黑勿 err=9 */
				if (black_cnt <= 1U
				    && white_cnt >= (uint8_t)LINE_FOLLOW_STRAIGHT_CRUISE_WHITE_MIN) {
					int8_t edge = line_follow_clamp_err(s_track_err);

					if (line_follow_abs8(edge) > 3) {
						if (edge > 3) {
							edge = 3;
						} else if (edge < -3) {
							edge = -3;
						}
					}
					s_line_err = edge;
				}
				s_line_err = line_follow_cap_straight_noise_err(
					s_line_err, white_cnt, black_cnt);
			}
#endif
		}
#if LINE_FOLLOW_PID_TEST_MODE
		err = s_pid_test_err;
#elif LINE_FOLLOW_SIMPLE_MODE
		err = s_track_err;
#else
		err = s_line_err;
#endif
		s_prev_black_cnt = black_cnt;
		line_follow_tick(err, (int16_t)LINE_FOLLOW_SPEED, ir_new);
		return;
	}

	line_follow_tick(s_last_err, (int16_t)LINE_FOLLOW_SPEED, 0u);
#endif /* !LINE_FOLLOW_MINIMAL_MODE */
}

int8_t LineFollow_GetLastErr(void)
{
	return s_last_err;
}

int16_t LineFollow_GetLastVz(void)
{
	return s_last_vz;
}

int16_t LineFollow_GetLastSpeed(void)
{
	return s_last_speed;
}

uint8_t LineFollow_IsCrossLeftActive(void)
{
#if LINE_FOLLOW_CROSS_LEFT_ENABLE
	return (s_cross_state == LINE_CROSS_LEFT_TURN) ? 1u : 0u;
#else
	return 0u;
#endif
}
