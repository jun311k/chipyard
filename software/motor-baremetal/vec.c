// Scalar / RVV / custom VFPID 위치 제어 모니터.
//
//   빌드: make -C software/motor-baremetal MAIN=vec CPU_HZ=50000000
//   대상: Rocket + Saturn VPU + VFPID + MotorControl 2ch, 50 MHz
//
// 세 위치 제어 명령은 같은 1 kHz 제어 흐름과 같은 PID 식을 사용한다.
//   sx: scalar PID
//   vx: standard RVV PID
//   cx: custom VFPID instruction
//   ox: fixed PWM with encoder cutoff
//
// PID 모드는 32축을 계산한다. 0/31번은 실축이고, 1~30번은 가상축이다.

#include <limits.h>
#include <stdint.h>

#include "uart.h"

#ifndef CPU_HZ
#define CPU_HZ 50000000UL
#endif

#ifndef MOTOR_BASE
#define MOTOR_BASE 0x4000UL
#endif

#define MOTOR_STRIDE 0x20UL
#define MOTOR_NCH    2

#define M_CTRL   0x00
#define M_DUTY   0x04
#define M_PERIOD 0x08
#define M_COUNT  0x0C
#define M_ENCPOS 0x10

#define CTRL_EN  (1u << 0)
#define CTRL_DIR (1u << 1)

#define MREG(ch, off) \
	(*(volatile uint32_t *)(MOTOR_BASE + (unsigned long)(ch) * MOTOR_STRIDE + (off)))

#define DEFAULT_PERIOD 5000
#define MAX_DUTY       4000.0

// JGA25-370, 11 PPR, 4x quadrature, nominal 103:1 gearbox.
#define COUNTS_PER_OUTPUT_REV (11L * 4L * 103L)
#define MDEG_PER_REV          360000L

static const char *skip_ws(const char *s)
{
	while (*s == ' ' || *s == '\t')
		s++;
	return s;
}

static int parse_num(const char **pp, unsigned long *out)
{
	const char *s = skip_ws(*pp);
	unsigned base = 10;
	unsigned long v = 0;
	int any = 0;

	if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
		base = 16;
		s += 2;
	}
	for (;;) {
		char c = *s;
		unsigned d;

		if (c >= '0' && c <= '9')                    d = (unsigned)(c - '0');
		else if (base == 16 && c >= 'a' && c <= 'f') d = (unsigned)(c - 'a' + 10);
		else if (base == 16 && c >= 'A' && c <= 'F') d = (unsigned)(c - 'A' + 10);
		else break;

		if (v > (ULONG_MAX - d) / base)
			return 0;
		v = v * base + d;
		s++;
		any = 1;
	}
	if (!any)
		return 0;
	*pp = s;
	*out = v;
	return 1;
}

static int parse_snum(const char **pp, long *out)
{
	const char *s = skip_ws(*pp);
	unsigned long v;
	int neg = 0;

	if (*s == '-') {
		neg = 1;
		s++;
	}
	if (!parse_num(&s, &v) || v > LONG_MAX)
		return 0;
	*out = neg ? -(long)v : (long)v;
	*pp = s;
	return 1;
}

static int parse_angle(const char **pp, long *millidegrees, long *counts)
{
	const char *s = skip_ws(*pp);
	int negative = *s == '-';
	int any_digit = 0;
	long whole = 0, fraction = 0, place = 100;
	long angle, magnitude;

	if (negative || *s == '+')
		s++;
	while (*s >= '0' && *s <= '9') {
		whole = whole * 10 + (*s++ - '0');
		if (whole > INT32_MAX)
			return 0;
		any_digit = 1;
	}
	if (*s == '.') {
		s++;
		while (place > 0 && *s >= '0' && *s <= '9') {
			fraction += (*s++ - '0') * place;
			place /= 10;
			any_digit = 1;
		}
	}
	if (!any_digit || (*s != '\0' && *s != ' ' && *s != '\t'))
		return 0;
	angle = whole * 1000 + fraction;
	magnitude = (angle * COUNTS_PER_OUTPUT_REV + MDEG_PER_REV / 2) / MDEG_PER_REV;
	if (magnitude > INT32_MAX || (angle != 0 && magnitude == 0))
		return 0;
	*millidegrees = negative ? -angle : angle;
	*counts = negative ? -magnitude : magnitude;
	*pp = s;
	return 1;
}

// Baremetal monitor에는 부동소수점 문자열 파서가 없으므로 PID gain은
// milli-unit 정수로 받는다. 1000은 1.000, 1은 0.001이다.
static int parse_gain_milli(const char **pp, long *milli, double *gain)
{
	long value;

	if (!parse_snum(pp, &value) || value < -1000000L || value > 1000000L)
		return 0;
	*milli = value;
	*gain = (double)value / 1000.0;
	return 1;
}

typedef struct {
	double sp, cp, kp, ki, kd, i_prev, e_prev, out;
} act_t;

#define PID_LANES         32
#define RVV_BATCH_LANES    8
#define VFPID_BATCH_LANES  4
#define VIRTUAL_SPEED_CPS  200.0

static const unsigned motor_lanes[MOTOR_NCH] = { 0, PID_LANES - 1 };

static act_t acts[PID_LANES] __attribute__((aligned(64)));
static double sp_a[PID_LANES], cp_a[PID_LANES], kp_a[PID_LANES];
static double ki_a[PID_LANES], kd_a[PID_LANES], ip_a[PID_LANES];
static double ep_a[PID_LANES], out_a[PID_LANES];

static inline uint64_t rdmcycle(void)
{
	uint64_t value;
	__asm__ __volatile__("csrr %0, mcycle" : "=r"(value) :: "memory");
	return value;
}

static void motors_off(void)
{
	unsigned ch;

	for (ch = 0; ch < MOTOR_NCH; ch++) {
		MREG(ch, M_DUTY) = 0;
		MREG(ch, M_CTRL) = 0;
	}
}

static long motor_set_signed_duty(unsigned ch, double command)
{
	unsigned dir = command < 0.0;
	double magnitude = dir ? -command : command;
	uint32_t ctrl = CTRL_EN | (dir ? CTRL_DIR : 0);

	if (magnitude > MAX_DUTY)
		magnitude = MAX_DUTY;
	if (((MREG(ch, M_CTRL) ^ ctrl) & CTRL_DIR) != 0)
		MREG(ch, M_DUTY) = 0;
	MREG(ch, M_CTRL) = ctrl;
	MREG(ch, M_DUTY) = (uint32_t)magnitude;
	return dir ? -(long)magnitude : (long)magnitude;
}

static double scalar_pid(act_t *a, double dt)
{
	double error = a->sp - a->cp;
	double integral = a->i_prev + error * dt;
	double derivative = (error - a->e_prev) / dt;
	double output = a->kp * error + a->ki * integral + a->kd * derivative;

	a->i_prev = integral;
	a->e_prev = error;
	a->out = output;
	return output;
}

// One e64,m1 batch on the 512-bit VLEN target.
static void rvv_pid(unsigned lane, const double *dt)
{
	double inv = 1.0 / *dt;

	__asm__ __volatile__(
		"vsetivli t0, %[count], e64, m1, ta, ma\n\t"
		"vle64.v  v1, (%[sp])\n\t"
		"vle64.v  v2, (%[cp])\n\t"
		"vfsub.vv v3, v1, v2\n\t"
		"vle64.v  v4, (%[ip])\n\t"
		"vfmacc.vf v4, %[fdt], v3\n\t"
		"vle64.v  v5, (%[ep])\n\t"
		"vfsub.vv v6, v3, v5\n\t"
		"vfmul.vf v6, v6, %[fin]\n\t"
		"vle64.v  v7, (%[kp])\n\t"
		"vfmul.vv v7, v7, v3\n\t"
		"vle64.v  v8, (%[ki])\n\t"
		"vfmacc.vv v7, v8, v4\n\t"
		"vle64.v  v9, (%[kd])\n\t"
		"vfmacc.vv v7, v9, v6\n\t"
		"vse64.v  v4, (%[ip])\n\t"
		"vse64.v  v3, (%[ep])\n\t"
		"vse64.v  v7, (%[out])\n\t"
		:
		: [count]"i"(RVV_BATCH_LANES), [sp]"r"(sp_a + lane), [cp]"r"(cp_a + lane),
		  [ip]"r"(ip_a + lane), [ep]"r"(ep_a + lane), [kp]"r"(kp_a + lane),
		  [ki]"r"(ki_a + lane), [kd]"r"(kd_a + lane), [out]"r"(out_a + lane),
		  [fdt]"f"(*dt), [fin]"f"(inv)
		: "t0", "v1", "v2", "v3", "v4", "v5", "v6", "v7", "v8", "v9", "memory");
}

// Four AoS actuators in v1..v4, processed by one custom VFPID instruction.
static void vfpid4(act_t *a, const double *dt)
{
	__asm__ __volatile__(
		"vsetivli t0, 8, e64, m1, ta, ma\n\t"
		"fld fa0, (%1)\n\t"
		"vle64.v v1, (%0)\n\t"
		"addi t1, %0, 64\n\t"
		"vle64.v v2, (t1)\n\t"
		"addi t2, t1, 64\n\t"
		"vle64.v v3, (t2)\n\t"
		"addi t3, t2, 64\n\t"
		"vle64.v v4, (t3)\n\t"
		".word 0x0e155257\n\t"
		"vse64.v v1, (%0)\n\t"
		"vse64.v v2, (t1)\n\t"
		"vse64.v v3, (t2)\n\t"
		"vse64.v v4, (t3)\n\t"
		:
		: "r"(a), "r"(dt)
		: "t0", "t1", "t2", "t3", "fa0", "v1", "v2", "v3", "v4", "memory");
}

enum pid_mode {
	PID_SCALAR,
	PID_RVV,
	PID_CUSTOM,
	PID_DISABLED
};

static const char *const mode_name[] = { "scalar", "RVV", "VFPID", "no-PID" };
static const char *const mode_cmd[] = { "sx", "vx", "cx", "ox" };

static void controllers_init(double kp, double ki, double kd)
{
	unsigned lane;

	for (lane = 0; lane < PID_LANES; lane++) {
		acts[lane] = (act_t){ .kp = kp, .ki = ki, .kd = kd };
		sp_a[lane] = cp_a[lane] = ip_a[lane] = ep_a[lane] = out_a[lane] = 0.0;
		kp_a[lane] = kp;
		ki_a[lane] = ki;
		kd_a[lane] = kd;
	}
}

static void controller_reset_lane(unsigned lane)
{
	acts[lane].i_prev = 0.0;
	acts[lane].e_prev = 0.0;
	acts[lane].out = 0.0;
	ip_a[lane] = 0.0;
	ep_a[lane] = 0.0;
	out_a[lane] = 0.0;
}

static void controller_set_input(unsigned lane, double setpoint, double current)
{
	acts[lane].sp = sp_a[lane] = setpoint;
	acts[lane].cp = cp_a[lane] = current;
}

static void controller_set_inputs(const double *setpoint, const double *current,
				  unsigned long tick)
{
	unsigned ch, lane;

	for (ch = 0; ch < MOTOR_NCH; ch++)
		controller_set_input(motor_lanes[ch], setpoint[ch], current[ch]);
	for (lane = 1; lane < PID_LANES - 1; lane++) {
		double feedback = 120.0 + (double)((lane * 17UL + tick * 3UL) % 80UL);

		controller_set_input(lane, VIRTUAL_SPEED_CPS, feedback);
	}
}

static double controller_output(enum pid_mode mode, unsigned lane)
{
	return mode == PID_RVV ? out_a[lane] : acts[lane].out;
}

static void controller_step(enum pid_mode mode, const double *dt)
{
	unsigned lane;

	switch (mode) {
	case PID_SCALAR:
		for (lane = 0; lane < PID_LANES; lane++)
			scalar_pid(&acts[lane], *dt);
		break;
	case PID_RVV:
		for (lane = 0; lane < PID_LANES; lane += RVV_BATCH_LANES)
			rvv_pid(lane, dt);
		break;
	case PID_CUSTOM:
		for (lane = 0; lane < PID_LANES; lane += VFPID_BATCH_LANES)
			vfpid4(acts + lane, dt);
		break;
	case PID_DISABLED:
		break;
	}
}

#define POS_HZ                  1000UL
#define POS_TICK_CYC            (CPU_HZ / POS_HZ)
#define POS_DEFAULT_SECS        10UL
#define POS_MAX_SECS            30UL
#define POS_TOLERANCE           8L
#define POS_SPEED_WINDOW_TICKS  (POS_HZ / 100UL)
#define POS_TO_SPEED_KP         1.0
#define POS_MAX_SPEED_CPS       1000.0
#define POS_MIN_SPEED_CPS       100.0
#define POS_ACCEL_CPS2          10000.0
#define POS_BASE_DUTY           3000.0
#define POS_DEFAULT_KP          1.0
#define POS_DEFAULT_KI          10.0
#define POS_DEFAULT_KD          0.001
#define TRACE_HZ                100UL
#define TRACE_INTERVAL          (POS_HZ / TRACE_HZ)
#define TRACE_POST_STOP_SAMPLES (TRACE_HZ * 3UL / 10UL)
#define TRACE_SAMPLE_CYC        (CPU_HZ / TRACE_HZ)
#define TRACE_MAX               (POS_MAX_SECS * TRACE_HZ + 1UL + TRACE_POST_STOP_SAMPLES)

typedef struct {
	uint64_t cycles;
	long pos[MOTOR_NCH], error[MOTOR_NCH], speed[MOTOR_NCH];
	long speed_cmd[MOTOR_NCH], duty[MOTOR_NCH];
} trace_t;

static trace_t traces[TRACE_MAX];

static long counts_to_mdeg(long counts)
{
	long half_count = COUNTS_PER_OUTPUT_REV / 2;
	long rounding = counts < 0 ? -half_count : half_count;

	return (counts * MDEG_PER_REV + rounding) / COUNTS_PER_OUTPUT_REV;
}

static void trace_sample(trace_t *sample, uint64_t cycles, const long *pos,
			 const long *error, const long *speed, const double *speed_cmd,
			 const long *duty)
{
	unsigned ch;

	sample->cycles = cycles;
	for (ch = 0; ch < MOTOR_NCH; ch++) {
		sample->pos[ch] = pos[ch];
		sample->error[ch] = error[ch];
		sample->speed[ch] = speed[ch];
		sample->speed_cmd[ch] = (long)speed_cmd[ch];
		sample->duty[ch] = duty[ch];
	}
}

static void trace_after_stop(unsigned long count, uint64_t first_cycle, uint64_t stop_cycle,
			     const long *goal_pos)
{
	unsigned long after;

	for (after = 1; after <= TRACE_POST_STOP_SAMPLES; after++) {
		trace_t *previous = &traces[count + after - 1];
		trace_t *sample = &traces[count + after];
		uint64_t now, elapsed;
		unsigned ch;

		do {
			now = rdmcycle();
		} while (now - stop_cycle < after * TRACE_SAMPLE_CYC);
		sample->cycles = now - first_cycle;
		elapsed = sample->cycles - previous->cycles;
		for (ch = 0; ch < MOTOR_NCH; ch++) {
			long pos = (int32_t)MREG(ch, M_ENCPOS);
			long delta = (int32_t)((uint32_t)pos - (uint32_t)previous->pos[ch]);

			sample->pos[ch] = pos;
			sample->error[ch] = (int32_t)((uint32_t)goal_pos[ch] - (uint32_t)pos);
			sample->speed[ch] = delta * (long)CPU_HZ / (long)elapsed;
			sample->speed_cmd[ch] = 0;
			sample->duty[ch] = 0;
		}
	}
}

static void cmd_position(enum pid_mode mode, const char *p)
{
	static const double dt = 1.0 / (double)POS_HZ;
	const int with_pid = mode != PID_DISABLED;
	unsigned ch, lane;
	unsigned long secs = POS_DEFAULT_SECS;
	unsigned long tick, ticks, overruns = 0, trace_count = 0, stop_sample;
	unsigned long speed_window_count;
	uint64_t first_cycle, stop_cycle;
	uint64_t kernel_min = ~(uint64_t)0, kernel_max = 0;
	uint64_t work_min = ~(uint64_t)0, work_max = 0;
	long angle_mdeg[MOTOR_NCH], delta[MOTOR_NCH], start_pos[MOTOR_NCH], goal_pos[MOTOR_NCH];
	long pos[MOTOR_NCH] = { 0, 0 }, pos_error[MOTOR_NCH] = { 0, 0 };
	long speed_history[MOTOR_NCH][POS_SPEED_WINDOW_TICKS];
	long speed[MOTOR_NCH] = { 0, 0 }, actual_duty[MOTOR_NCH] = { 0, 0 };
	long kp_milli = 1000, ki_milli = 10000, kd_milli = 1;
	double kp = POS_DEFAULT_KP, ki = POS_DEFAULT_KI, kd = POS_DEFAULT_KD;
	double wanted_speed[MOTOR_NCH], speed_cmd[MOTOR_NCH] = { 0.0, 0.0 };
	double current[MOTOR_NCH], command, virtual_sum = 0.0;
	unsigned disabled_mask = 0, within_mask = 0;
	int aborted = 0;

	if (!parse_angle(&p, &angle_mdeg[0], &delta[0]) ||
	    !parse_angle(&p, &angle_mdeg[1], &delta[1])) {
		kprintf("  ! usage: %s <deg0> <deg1> [sec]%s\r\n", mode_cmd[mode],
			with_pid ? " [Kp_milli Ki_milli Kd_milli]" : "");
		return;
	}
	if (parse_num(&p, &secs) && (secs < 1 || secs > POS_MAX_SECS)) {
		kprintf("  ! seconds must be 1..%lu\r\n", POS_MAX_SECS);
		return;
	}
	if (*skip_ws(p) != '\0' &&
	    (!with_pid || !parse_gain_milli(&p, &kp_milli, &kp) ||
	     !parse_gain_milli(&p, &ki_milli, &ki) ||
	     !parse_gain_milli(&p, &kd_milli, &kd) || *skip_ws(p) != '\0')) {
		kprintf("  ! example: %s 90 90 10%s\r\n", mode_cmd[mode],
			with_pid ? " 1000 10000 1" : "");
		return;
	}

	if (with_pid)
		controllers_init(kp, ki, kd);
	for (ch = 0; ch < MOTOR_NCH; ch++) {
		start_pos[ch] = (int32_t)MREG(ch, M_ENCPOS);
		goal_pos[ch] = (long)(int32_t)((uint32_t)start_pos[ch] + (uint32_t)delta[ch]);
		for (lane = 0; lane < POS_SPEED_WINDOW_TICKS; lane++)
			speed_history[ch][lane] = start_pos[ch];
		MREG(ch, M_PERIOD) = DEFAULT_PERIOD;
		MREG(ch, M_DUTY) = 0;
		MREG(ch, M_CTRL) = 0;
		if (delta[ch] == 0)
			disabled_mask |= 1u << ch;
	}
	within_mask = disabled_mask;
	ticks = secs * POS_HZ;

	kprintf("  %s dual position: timeout=%lu s\r\n", mode_name[mode], secs);
	for (ch = 0; ch < MOTOR_NCH; ch++)
		kprintf("    ch%u start=%ld goal=%ld delta=%ld\r\n",
			ch, start_pos[ch], goal_pos[ch], delta[ch]);
	kprintf("  requested angle (mdeg): ch0=%ld ch1=%ld, %ld counts/output revolution\r\n",
		angle_mdeg[0], angle_mdeg[1], COUNTS_PER_OUTPUT_REV);
	if (with_pid) {
		kputs("  1 kHz, 32 PID axes: ch0=axis0, ch1=axis31, axes1..30 virtual\r\n");
		kprintf("  gains: Kp=%ld Ki=%ld Kd=%ld milli-units; tolerance=%ld\r\n",
			kp_milli, ki_milli, kd_milli, POS_TOLERANCE);
	} else {
		kprintf("  fixed PWM: duty=%ld/%d; encoder cutoff at target; tolerance=%ld\r\n",
			(long)POS_BASE_DUTY, DEFAULT_PERIOD, POS_TOLERANCE);
	}
	kprintf("  running without UART prints; press any key to stop\r\n");
	while (kgetc_nb() >= 0)
		;

	first_cycle = rdmcycle();
	for (tick = 0; tick < ticks; tick++) {
		uint64_t start = rdmcycle();
		uint64_t kernel_start, kernel_cycles, work_cycles, elapsed;
		unsigned long history_index = tick % POS_SPEED_WINDOW_TICKS;

		if (kgetc_nb() >= 0) {
			aborted = 1;
			break;
		}

		speed_window_count = tick + 1;
		if (speed_window_count > POS_SPEED_WINDOW_TICKS)
			speed_window_count = POS_SPEED_WINDOW_TICKS;
		if (with_pid)
			within_mask = disabled_mask;

		for (ch = 0; ch < MOTOR_NCH; ch++) {
			long old_pos, remaining;

			pos[ch] = (int32_t)MREG(ch, M_ENCPOS);
			old_pos = speed_history[ch][history_index];
			speed_history[ch][history_index] = pos[ch];
			speed[ch] = (long)(int32_t)((uint32_t)pos[ch] - (uint32_t)old_pos);
			speed[ch] = speed[ch] * (long)POS_HZ / (long)speed_window_count;
			pos_error[ch] = (long)(int32_t)((uint32_t)goal_pos[ch] - (uint32_t)pos[ch]);

			remaining = delta[ch] < 0 ? -pos_error[ch] : pos_error[ch];
			if (remaining <= POS_TOLERANCE && (!with_pid || remaining >= -POS_TOLERANCE))
				within_mask |= 1u << ch;

			if (within_mask & (1u << ch)) {
				MREG(ch, M_DUTY) = 0;
				MREG(ch, M_CTRL) = 0;
				actual_duty[ch] = 0;
				if (with_pid)
					controller_reset_lane(motor_lanes[ch]);
				wanted_speed[ch] = 0.0;
				speed_cmd[ch] = 0.0;
				current[ch] = 0.0;
				continue;
			}
			if (!with_pid)
				continue;

			wanted_speed[ch] = (double)pos_error[ch] * POS_TO_SPEED_KP;
			if (wanted_speed[ch] > POS_MAX_SPEED_CPS)
				wanted_speed[ch] = POS_MAX_SPEED_CPS;
			if (wanted_speed[ch] < -POS_MAX_SPEED_CPS)
				wanted_speed[ch] = -POS_MAX_SPEED_CPS;
			if (wanted_speed[ch] > 0.0 && wanted_speed[ch] < POS_MIN_SPEED_CPS)
				wanted_speed[ch] = POS_MIN_SPEED_CPS;
			if (wanted_speed[ch] < 0.0 && wanted_speed[ch] > -POS_MIN_SPEED_CPS)
				wanted_speed[ch] = -POS_MIN_SPEED_CPS;

			if (speed_cmd[ch] < wanted_speed[ch]) {
				speed_cmd[ch] += POS_ACCEL_CPS2 / (double)POS_HZ;
				if (speed_cmd[ch] > wanted_speed[ch])
					speed_cmd[ch] = wanted_speed[ch];
			} else if (speed_cmd[ch] > wanted_speed[ch]) {
				speed_cmd[ch] -= POS_ACCEL_CPS2 / (double)POS_HZ;
				if (speed_cmd[ch] < wanted_speed[ch])
					speed_cmd[ch] = wanted_speed[ch];
			}
			current[ch] = (double)speed[ch];
		}
		if (within_mask == (1u << MOTOR_NCH) - 1u)
			break;

		if (with_pid) {
			controller_set_inputs(speed_cmd, current, tick);
			kernel_start = rdmcycle();
			controller_step(mode, &dt);
			kernel_cycles = rdmcycle() - kernel_start;
			if (kernel_cycles < kernel_min)
				kernel_min = kernel_cycles;
			if (kernel_cycles > kernel_max)
				kernel_max = kernel_cycles;
		}

		for (ch = 0; ch < MOTOR_NCH; ch++) {
			if (within_mask & (1u << ch))
				continue;
			if (with_pid) {
				command = speed_cmd[ch] > 0.0 ? POS_BASE_DUTY : -POS_BASE_DUTY;
				command += controller_output(mode, motor_lanes[ch]);
				actual_duty[ch] = motor_set_signed_duty(ch, command);
			} else if (actual_duty[ch] == 0) {
				command = delta[ch] > 0 ? POS_BASE_DUTY : -POS_BASE_DUTY;
				actual_duty[ch] = motor_set_signed_duty(ch, command);
			}
		}

		work_cycles = rdmcycle() - start;
		if (work_cycles < work_min)
			work_min = work_cycles;
		if (work_cycles > work_max)
			work_max = work_cycles;

		if ((tick % TRACE_INTERVAL) == 0)
			trace_sample(&traces[trace_count++], start - first_cycle,
				     pos, pos_error, speed, speed_cmd, actual_duty);

		elapsed = rdmcycle() - start;
		if (elapsed >= POS_TICK_CYC)
			overruns++;
		else
			while (rdmcycle() - start < POS_TICK_CYC)
				;
	}

	motors_off();
	stop_cycle = rdmcycle();
	for (ch = 0; ch < MOTOR_NCH; ch++) {
		pos[ch] = (int32_t)MREG(ch, M_ENCPOS);
		pos_error[ch] = (long)(int32_t)((uint32_t)goal_pos[ch] - (uint32_t)pos[ch]);
		speed_cmd[ch] = 0.0;
		actual_duty[ch] = 0;
	}
	// The first stop row uses the last controller speed estimate.
	stop_sample = trace_count;
	trace_sample(&traces[stop_sample], stop_cycle - first_cycle,
		     pos, pos_error, speed, speed_cmd, actual_duty);
	trace_after_stop(stop_sample, first_cycle, stop_cycle, goal_pos);
	trace_count = stop_sample + 1 + TRACE_POST_STOP_SAMPLES;

	kputs("TRACE_BEGIN\r\nt_us,ch,pos,goal,err,speed,cmd,duty,stopped,rel_pos_mdeg,rel_goal_mdeg\r\n");
	for (lane = 0; lane < trace_count; lane++) {
		const trace_t *t = &traces[lane];
		unsigned long time_us = (unsigned long)(t->cycles * 1000000ULL / CPU_HZ);

		for (ch = 0; ch < MOTOR_NCH; ch++) {
			long relative_pos = (int32_t)((uint32_t)t->pos[ch] - (uint32_t)start_pos[ch]);

			kprintf("%lu,%u,%ld,%ld,%ld,%ld,%ld,%ld,%u,%ld,%ld\r\n", time_us, ch,
				t->pos[ch], goal_pos[ch], t->error[ch], t->speed[ch],
				t->speed_cmd[ch], t->duty[ch], (unsigned)(lane >= stop_sample),
				counts_to_mdeg(relative_pos), counts_to_mdeg(delta[ch]));
		}
	}
	kputs("TRACE_END\r\n");

	if (kernel_min == ~(uint64_t)0)
		kernel_min = 0;
	if (work_min == ~(uint64_t)0)
		work_min = 0;
	kprintf("  %s dual position %s: ticks=%lu (%lu ms), overruns=%lu\r\n",
		mode_name[mode], within_mask == (1u << MOTOR_NCH) - 1u ? "reached"
			: (aborted ? "stopped" : "timeout"),
		tick, tick * 1000UL / POS_HZ, overruns);
	for (ch = 0; ch < MOTOR_NCH; ch++)
		kprintf("    ch%u pos=%ld goal=%ld err=%ld %s\r\n", ch, pos[ch], goal_pos[ch],
			pos_error[ch], within_mask & (1u << ch) ? "reached" : "not reached");
	kprintf("  PID kernel min/max=%lu/%lu cyc, loop work min/max=%lu/%lu cyc\r\n",
		(unsigned long)kernel_min, (unsigned long)kernel_max,
		(unsigned long)work_min, (unsigned long)work_max);
	if (with_pid) {
		for (lane = 1; lane < PID_LANES - 1; lane++)
			virtual_sum += controller_output(mode, lane);
	}
	kprintf("  PID axis updates=%lu, virtual final output sum (milli-duty)=%ld\r\n",
		with_pid ? tick * PID_LANES : 0UL, (long)(virtual_sum * 1000.0));
}

static void show(void)
{
	unsigned ch;

	kprintf("  ch  en dir     duty   period   pwmcnt   encpos\r\n");
	for (ch = 0; ch < MOTOR_NCH; ch++) {
		uint32_t ctrl = MREG(ch, M_CTRL);

		kprintf("  %2u  %2u %3u %8u %8u %8u %8d\r\n",
			ch, ctrl & CTRL_EN, (ctrl & CTRL_DIR) >> 1,
			MREG(ch, M_DUTY), MREG(ch, M_PERIOD),
			MREG(ch, M_COUNT), (int32_t)MREG(ch, M_ENCPOS));
	}
}

static void help(void)
{
	kprintf("  sx <deg0> <deg1> [sec] [Kp_milli Ki_milli Kd_milli]  scalar\r\n");
	kprintf("  vx <deg0> <deg1> [sec] [Kp_milli Ki_milli Kd_milli]  RVV\r\n");
	kprintf("  cx <deg0> <deg1> [sec] [Kp_milli Ki_milli Kd_milli]  VFPID\r\n");
	kprintf("  ox <deg0> <deg1> [sec]  fixed PWM, encoder cutoff, no PID\r\n");
	kprintf("  default gains: Kp=1000 Ki=10000 Kd=1 -> 1.000, 10.000, 0.001\r\n");
	kprintf("  relative output-shaft degrees, up to 3 decimals; 0 disables one motor\r\n");
	kprintf("  1 kHz, sec=timeout, speed=counts/s; sx/vx/cx compute 32 PID axes\r\n");
	kprintf("  i status / o stop / h help\r\n");
}

static void handle(const char *p)
{
	p = skip_ws(p);
	if (*p == '\0')
		return;

	if (p[1] == 'x' && (p[2] == '\0' || p[2] == ' ' || p[2] == '\t')) {
		switch (p[0]) {
		case 's': cmd_position(PID_SCALAR, p + 2); return;
		case 'v': cmd_position(PID_RVV, p + 2); return;
		case 'c': cmd_position(PID_CUSTOM, p + 2); return;
		case 'o': cmd_position(PID_DISABLED, p + 2); return;
		}
	}

	if (p[1] == '\0' || p[1] == ' ' || p[1] == '\t') {
		switch (p[0]) {
		case '?':
		case 'h': help(); return;
		case 'i': show(); return;
		case 'o':
			motors_off();
			kprintf("  STOP both\r\n");
			return;
		}
	}

	kprintf("  ! unknown command (? for help)\r\n");
}

static void readline(char *buf, int max)
{
	int n = 0;

	for (;;) {
		int c = kgetc();

		if (c == '\r' || c == '\n') {
			kputs("\r\n");
			break;
		}
		if (c == 0x7f || c == 0x08) {
			if (n > 0) {
				n--;
				kputs("\b \b");
			}
			continue;
		}
		if (c < 0x20 || c > 0x7e)
			continue;
		if (n < max - 1) {
			buf[n++] = (char)c;
			kputc((char)c);
		}
	}
	buf[n] = '\0';
}

static char line[96];

int main(void)
{
	unsigned ch;

	uart_init();
	motors_off();
	for (ch = 0; ch < MOTOR_NCH; ch++)
		MREG(ch, M_PERIOD) = DEFAULT_PERIOD;

	kprintf("\r\n=== motor position monitor (scalar/RVV/VFPID/no-PID) ===\r\n");
	kprintf("  cpu=%lu Hz, control=%lu Hz, pwm=%lu Hz\r\n",
		(unsigned long)CPU_HZ, POS_HZ, (unsigned long)CPU_HZ / DEFAULT_PERIOD);
	kputs("  angle input: relative output-shaft degrees; 32 PID axes (2 physical + 30 virtual)\r\n");
	kprintf("  '?' for help.\r\n");

	for (;;) {
		kprintf("motor> ");
		readline(line, (int)sizeof(line));
		handle(line);
	}
}
