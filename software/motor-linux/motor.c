// Linux userspace dual-motor position controller for the Chipyard VCU118.
//
// sx is scalar, vx uses standard RVV instructions, and cx uses the custom
// VFPID instruction. Motor registers are mapped through /dev/mem.

#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#ifndef CPU_HZ
#define CPU_HZ 50000000UL
#endif

#define MOTOR_BASE   0x4000UL
#define MOTOR_MAP_SZ 0x1000UL
#define MOTOR_STRIDE 0x20UL
#define MOTOR_NCH    2
#define M_CTRL       0x00
#define M_DUTY       0x04
#define M_PERIOD     0x08
#define M_COUNT      0x0c
#define M_ENCPOS     0x10
#define CTRL_EN      (1u << 0)
#define CTRL_DIR     (1u << 1)
#define DEFAULT_PERIOD 5000u
#define MAX_DUTY       4000.0

#define PID_LANES 4
#define SKEW_CONTROLLERS        32UL
#define SKEW_RVV_LANES          8UL
#define SKEW_SPEED_CPS          200.0
#define SKEW_DEFAULT_SECS       3UL
#define POS_HZ                  1000UL
#define POS_DEFAULT_SECS        10UL
#define POS_MAX_SECS            30UL
#define POS_TOLERANCE           8L
#define POS_SPEED_WINDOW_TICKS  (POS_HZ / 100UL)
#define POS_TO_SPEED_KP         1.0
#define POS_MAX_SPEED_CPS       1000.0
#define POS_MIN_SPEED_CPS       100.0
#define POS_ACCEL_CPS2          10000.0
#define POS_BASE_DUTY           3000.0
#define TRACE_INTERVAL          (POS_HZ / 4UL)
#define TRACE_MAX               (POS_MAX_SECS * 4UL + 2UL)

/* JGA25-370: 11 PPR encoder, 4x quadrature decoding, nominal 103:1 gear. */
#define ENCODER_PPR             11UL
#define QUADRATURE_COUNTS       4UL
#define GEAR_RATIO              103UL
#define COUNTS_PER_OUTPUT_REV   (ENCODER_PPR * QUADRATURE_COUNTS * GEAR_RATIO)

static volatile uint32_t *motor_regs;
static volatile sig_atomic_t stop_requested;
#define MREG(ch, off) \
	motor_regs[((unsigned long)(ch) * MOTOR_STRIDE + (off)) / sizeof(uint32_t)]

typedef struct {
	double sp, cp, kp, ki, kd, i_prev, e_prev, out;
} act_t;

typedef struct {
	unsigned long tick;
	long pos[MOTOR_NCH], error[MOTOR_NCH], speed[MOTOR_NCH];
	long speed_cmd[MOTOR_NCH], duty[MOTOR_NCH];
} trace_t;

enum pid_mode { PID_SCALAR, PID_RVV, PID_CUSTOM };
static const char *const mode_name[] = { "scalar", "RVV", "VFPID" };
static const char *const mode_cmd[] = { "sx", "vx", "cx" };

static act_t acts[PID_LANES] __attribute__((aligned(64)));
static double sp_a[PID_LANES], cp_a[PID_LANES], kp_a[PID_LANES];
static double ki_a[PID_LANES], kd_a[PID_LANES], ip_a[PID_LANES];
static double ep_a[PID_LANES], out_a[PID_LANES];
static trace_t traces[TRACE_MAX];

/* Two endpoints are real motors; the remaining 30 controllers stay in RAM. */
static act_t skew_acts[SKEW_CONTROLLERS] __attribute__((aligned(64)));
static double skew_sp[SKEW_CONTROLLERS], skew_cp[SKEW_CONTROLLERS];
static double skew_kp[SKEW_CONTROLLERS], skew_ki[SKEW_CONTROLLERS];
static double skew_kd[SKEW_CONTROLLERS], skew_ip[SKEW_CONTROLLERS];
static double skew_ep[SKEW_CONTROLLERS], skew_out[SKEW_CONTROLLERS];

static inline uint64_t rdcycle64(void)
{
	uint64_t value;
	__asm__ __volatile__("rdcycle %0" : "=r"(value));
	return value;
}

static void on_signal(int signo)
{
	(void)signo;
	stop_requested = 1;
}

static int map_motor(void)
{
	int fd = open("/dev/mem", O_RDWR | O_SYNC);
	if (fd < 0) {
		perror("open /dev/mem");
		return -1;
	}
	motor_regs = mmap(NULL, MOTOR_MAP_SZ, PROT_READ | PROT_WRITE,
			  MAP_SHARED, fd, MOTOR_BASE);
	close(fd);
	if (motor_regs == MAP_FAILED) {
		motor_regs = NULL;
		perror("mmap motor MMIO");
		return -1;
	}
	return 0;
}

static void unmap_motor(void)
{
	if (motor_regs != NULL)
		munmap((void *)motor_regs, MOTOR_MAP_SZ);
	motor_regs = NULL;
}

static void motors_off(void)
{
	unsigned ch;
	if (motor_regs == NULL)
		return;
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

static long motor_set_forward_duty(unsigned ch, double command)
{
	return motor_set_signed_duty(ch, command < 0.0 ? 0.0 : command);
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

static void rvv_pid_arrays(unsigned long cnt, const double *sp, const double *cp,
			   const double *kp, const double *ki, const double *kd,
			   double *ip, double *ep, double *out, const double *dt)
{
	double inv = 1.0 / *dt;
	__asm__ __volatile__(
		"vsetvli  t0, %[c], e64, m1, ta, ma\n\t"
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
		: [c]"r"(cnt), [sp]"r"(sp), [cp]"r"(cp),
		  [ip]"r"(ip), [ep]"r"(ep), [kp]"r"(kp),
		  [ki]"r"(ki), [kd]"r"(kd), [out]"r"(out),
		  [fdt]"f"(*dt), [fin]"f"(inv)
		: "t0", "v1", "v2", "v3", "v4", "v5", "v6", "v7", "v8", "v9", "memory");
}

static void rvv_pid(unsigned long cnt, const double *dt)
{
	rvv_pid_arrays(cnt, sp_a, cp_a, kp_a, ki_a, kd_a, ip_a, ep_a, out_a, dt);
}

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

#define VFPID_LOAD_REG(n) \
	"vle64.v v" #n ", (t1)\n\t" \
	"addi t1, t1, 64\n\t"
#define VFPID_STORE_REG(n) \
	"vse64.v v" #n ", (t1)\n\t" \
	"addi t1, t1, 64\n\t"

/* The custom sequencer expands the inclusive v0..v31 register range. */
static void vfpid32(act_t *a, const double *dt)
{
	__asm__ __volatile__(
		"vsetivli t0, 8, e64, m1, ta, ma\n\t"
		"fld fa0, (%1)\n\t"
		"mv t1, %0\n\t"
		VFPID_LOAD_REG(0) VFPID_LOAD_REG(1) VFPID_LOAD_REG(2) VFPID_LOAD_REG(3)
		VFPID_LOAD_REG(4) VFPID_LOAD_REG(5) VFPID_LOAD_REG(6) VFPID_LOAD_REG(7)
		VFPID_LOAD_REG(8) VFPID_LOAD_REG(9) VFPID_LOAD_REG(10) VFPID_LOAD_REG(11)
		VFPID_LOAD_REG(12) VFPID_LOAD_REG(13) VFPID_LOAD_REG(14) VFPID_LOAD_REG(15)
		VFPID_LOAD_REG(16) VFPID_LOAD_REG(17) VFPID_LOAD_REG(18) VFPID_LOAD_REG(19)
		VFPID_LOAD_REG(20) VFPID_LOAD_REG(21) VFPID_LOAD_REG(22) VFPID_LOAD_REG(23)
		VFPID_LOAD_REG(24) VFPID_LOAD_REG(25) VFPID_LOAD_REG(26) VFPID_LOAD_REG(27)
		VFPID_LOAD_REG(28) VFPID_LOAD_REG(29) VFPID_LOAD_REG(30) VFPID_LOAD_REG(31)
		".word 0x0e055fd7\n\t" /* vfpid64b.vf v31, v0, fa0 */
		"mv t1, %0\n\t"
		VFPID_STORE_REG(0) VFPID_STORE_REG(1) VFPID_STORE_REG(2) VFPID_STORE_REG(3)
		VFPID_STORE_REG(4) VFPID_STORE_REG(5) VFPID_STORE_REG(6) VFPID_STORE_REG(7)
		VFPID_STORE_REG(8) VFPID_STORE_REG(9) VFPID_STORE_REG(10) VFPID_STORE_REG(11)
		VFPID_STORE_REG(12) VFPID_STORE_REG(13) VFPID_STORE_REG(14) VFPID_STORE_REG(15)
		VFPID_STORE_REG(16) VFPID_STORE_REG(17) VFPID_STORE_REG(18) VFPID_STORE_REG(19)
		VFPID_STORE_REG(20) VFPID_STORE_REG(21) VFPID_STORE_REG(22) VFPID_STORE_REG(23)
		VFPID_STORE_REG(24) VFPID_STORE_REG(25) VFPID_STORE_REG(26) VFPID_STORE_REG(27)
		VFPID_STORE_REG(28) VFPID_STORE_REG(29) VFPID_STORE_REG(30) VFPID_STORE_REG(31)
		:
		: "r"(a), "r"(dt)
		: "t0", "t1", "fa0",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31", "memory");
}

static void controllers_init(double kp, double ki, double kd)
{
	unsigned lane;
	memset(acts, 0, sizeof(acts));
	memset(sp_a, 0, sizeof(sp_a));
	memset(cp_a, 0, sizeof(cp_a));
	memset(kp_a, 0, sizeof(kp_a));
	memset(ki_a, 0, sizeof(ki_a));
	memset(kd_a, 0, sizeof(kd_a));
	memset(ip_a, 0, sizeof(ip_a));
	memset(ep_a, 0, sizeof(ep_a));
	memset(out_a, 0, sizeof(out_a));
	for (lane = 0; lane < MOTOR_NCH; lane++) {
		acts[lane].kp = kp;
		acts[lane].ki = ki;
		acts[lane].kd = kd;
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

static void controller_step(enum pid_mode mode, const double *setpoint,
			    const double *current, double *output, const double *dt)
{
	unsigned lane;
	for (lane = 0; lane < MOTOR_NCH; lane++) {
		acts[lane].sp = setpoint[lane];
		acts[lane].cp = current[lane];
		sp_a[lane] = setpoint[lane];
		cp_a[lane] = current[lane];
	}
	switch (mode) {
	case PID_SCALAR:
		for (lane = 0; lane < PID_LANES; lane++)
			scalar_pid(&acts[lane], *dt);
		for (lane = 0; lane < MOTOR_NCH; lane++)
			output[lane] = acts[lane].out;
		break;
	case PID_RVV:
		rvv_pid(PID_LANES, dt);
		for (lane = 0; lane < MOTOR_NCH; lane++)
			output[lane] = out_a[lane];
		break;
	case PID_CUSTOM:
		vfpid4(acts, dt);
		for (lane = 0; lane < MOTOR_NCH; lane++)
			output[lane] = acts[lane].out;
		break;
	}
}

static int parse_long(const char *s, long min, long max, long *value)
{
	char *end;
	long parsed;
	errno = 0;
	parsed = strtol(s, &end, 0);
	if (errno != 0 || end == s || *end != '\0' || parsed < min || parsed > max)
		return -1;
	*value = parsed;
	return 0;
}

static int parse_degrees(const char *s, double *value)
{
	char *end;
	double parsed;
	errno = 0;
	parsed = strtod(s, &end);
	if (errno != 0 || end == s || *end != '\0' || !isfinite(parsed))
		return -1;
	*value = parsed;
	return 0;
}

static int degrees_to_counts(double degrees, long *counts)
{
	double raw = degrees * (double)COUNTS_PER_OUTPUT_REV / 360.0;

	if (raw >= (double)INT32_MAX + 0.5 || raw <= (double)INT32_MIN - 0.5)
		return -1;
	*counts = raw >= 0.0 ? (long)(raw + 0.5) : (long)(raw - 0.5);
	return 0;
}

static void timespec_add_ns(struct timespec *t, long ns)
{
	t->tv_nsec += ns;
	if (t->tv_nsec >= 1000000000L) {
		t->tv_sec++;
		t->tv_nsec -= 1000000000L;
	}
}

static int timespec_at_or_after(const struct timespec *a, const struct timespec *b)
{
	return a->tv_sec > b->tv_sec ||
	       (a->tv_sec == b->tv_sec && a->tv_nsec >= b->tv_nsec);
}

static int run_position(enum pid_mode mode, int argc, char **argv)
{
	static const double dt = 1.0 / (double)POS_HZ;
	unsigned ch, lane;
	unsigned long secs = POS_DEFAULT_SECS, tick, ticks, overruns = 0, trace_count = 0;
	unsigned long speed_window_count;
	uint64_t kernel_min = ~(uint64_t)0, kernel_max = 0;
	uint64_t work_min = ~(uint64_t)0, work_max = 0;
	long delta[MOTOR_NCH], start_pos[MOTOR_NCH], goal_pos[MOTOR_NCH];
	double delta_degrees[MOTOR_NCH];
	long pos[MOTOR_NCH] = { 0, 0 }, pos_error[MOTOR_NCH] = { 0, 0 };
	long speed_history[MOTOR_NCH][POS_SPEED_WINDOW_TICKS];
	long speed[MOTOR_NCH] = { 0, 0 }, actual_duty[MOTOR_NCH] = { 0, 0 };
	long kp_milli = 1000, ki_milli = 10000, kd_milli = 1;
	double kp, ki, kd, wanted_speed[MOTOR_NCH];
	double speed_cmd[MOTOR_NCH] = { 0.0, 0.0 }, current[MOTOR_NCH];
	double correction[MOTOR_NCH], command;
	unsigned disabled_mask = 0, within_mask = 0;
	struct timespec deadline, now;

	if (argc < 2 || argc == 4 || argc == 5 || argc > 6 ||
	    parse_degrees(argv[0], &delta_degrees[0]) != 0 ||
	    parse_degrees(argv[1], &delta_degrees[1]) != 0 ||
	    degrees_to_counts(delta_degrees[0], &delta[0]) != 0 ||
	    degrees_to_counts(delta_degrees[1], &delta[1]) != 0) {
		fprintf(stderr, "usage: %s <deg0> <deg1> [sec] [Kp_milli Ki_milli Kd_milli]\n",
			mode_cmd[mode]);
		fprintf(stderr, "degrees must be finite and fit in signed 32-bit encoder counts\n");
		return 2;
	}
	if (argc >= 3) {
		long parsed_secs;
		if (parse_long(argv[2], 1, POS_MAX_SECS, &parsed_secs) != 0) {
			fprintf(stderr, "seconds must be 1..%lu\n", POS_MAX_SECS);
			return 2;
		}
		secs = (unsigned long)parsed_secs;
	}
	if (argc == 6 &&
	    (parse_long(argv[3], -1000000L, 1000000L, &kp_milli) != 0 ||
	     parse_long(argv[4], -1000000L, 1000000L, &ki_milli) != 0 ||
	     parse_long(argv[5], -1000000L, 1000000L, &kd_milli) != 0)) {
		fprintf(stderr, "PID gains must be milli-unit integers in -1000000..1000000\n");
		return 2;
	}
	kp = (double)kp_milli / 1000.0;
	ki = (double)ki_milli / 1000.0;
	kd = (double)kd_milli / 1000.0;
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
	ticks = secs * POS_HZ;
	printf("%s dual position: timeout=%lu s, control=%lu Hz\n", mode_name[mode], secs, POS_HZ);
	printf("encoder scale: %lu counts/output rev (%.4f deg/count)\n",
	       (unsigned long)COUNTS_PER_OUTPUT_REV,
	       360.0 / (double)COUNTS_PER_OUTPUT_REV);
	for (ch = 0; ch < MOTOR_NCH; ch++)
		printf("  ch%u start=%ld goal=%ld delta=%.3f deg (%ld counts)\n", ch,
		       start_pos[ch], goal_pos[ch], delta_degrees[ch], delta[ch]);
	printf("gains: Kp=%ld Ki=%ld Kd=%ld milli-units; tolerance=%ld\n",
	       kp_milli, ki_milli, kd_milli, POS_TOLERANCE);
	printf("Ctrl-C stops both motors.\n");
	fflush(stdout);

	stop_requested = 0;
	clock_gettime(CLOCK_MONOTONIC, &deadline);
	timespec_add_ns(&deadline, 1000000000L / POS_HZ);
	for (tick = 0; tick < ticks && !stop_requested; tick++) {
		uint64_t start = rdcycle64(), kernel_start, kernel_cycles, work_cycles;
		unsigned long history_index = tick % POS_SPEED_WINDOW_TICKS;
		speed_window_count = tick + 1;
		if (speed_window_count > POS_SPEED_WINDOW_TICKS)
			speed_window_count = POS_SPEED_WINDOW_TICKS;
		within_mask = disabled_mask;

		for (ch = 0; ch < MOTOR_NCH; ch++) {
			long old_pos;
			pos[ch] = (int32_t)MREG(ch, M_ENCPOS);
			old_pos = speed_history[ch][history_index];
			speed_history[ch][history_index] = pos[ch];
			speed[ch] = (long)(int32_t)((uint32_t)pos[ch] - (uint32_t)old_pos);
			speed[ch] = speed[ch] * (long)POS_HZ / (long)speed_window_count;
			pos_error[ch] = (long)(int32_t)((uint32_t)goal_pos[ch] - (uint32_t)pos[ch]);
			if (pos_error[ch] >= -POS_TOLERANCE && pos_error[ch] <= POS_TOLERANCE)
				within_mask |= 1u << ch;
			if (within_mask & (1u << ch)) {
				MREG(ch, M_DUTY) = 0;
				MREG(ch, M_CTRL) = 0;
				controller_reset_lane(ch);
				wanted_speed[ch] = speed_cmd[ch] = current[ch] = 0.0;
				continue;
			}
			wanted_speed[ch] = (double)pos_error[ch] * POS_TO_SPEED_KP;
			if (wanted_speed[ch] > POS_MAX_SPEED_CPS) wanted_speed[ch] = POS_MAX_SPEED_CPS;
			if (wanted_speed[ch] < -POS_MAX_SPEED_CPS) wanted_speed[ch] = -POS_MAX_SPEED_CPS;
			if (wanted_speed[ch] > 0.0 && wanted_speed[ch] < POS_MIN_SPEED_CPS)
				wanted_speed[ch] = POS_MIN_SPEED_CPS;
			if (wanted_speed[ch] < 0.0 && wanted_speed[ch] > -POS_MIN_SPEED_CPS)
				wanted_speed[ch] = -POS_MIN_SPEED_CPS;
			if (speed_cmd[ch] < wanted_speed[ch]) {
				speed_cmd[ch] += POS_ACCEL_CPS2 / (double)POS_HZ;
				if (speed_cmd[ch] > wanted_speed[ch]) speed_cmd[ch] = wanted_speed[ch];
			} else if (speed_cmd[ch] > wanted_speed[ch]) {
				speed_cmd[ch] -= POS_ACCEL_CPS2 / (double)POS_HZ;
				if (speed_cmd[ch] < wanted_speed[ch]) speed_cmd[ch] = wanted_speed[ch];
			}
			current[ch] = (double)speed[ch];
		}
		if (within_mask == (1u << MOTOR_NCH) - 1u)
			break;

		kernel_start = rdcycle64();
		controller_step(mode, speed_cmd, current, correction, &dt);
		kernel_cycles = rdcycle64() - kernel_start;
		if (kernel_cycles < kernel_min) kernel_min = kernel_cycles;
		if (kernel_cycles > kernel_max) kernel_max = kernel_cycles;
		for (ch = 0; ch < MOTOR_NCH; ch++) {
			if (within_mask & (1u << ch)) {
				actual_duty[ch] = 0;
				continue;
			}
			command = speed_cmd[ch] > 0.0 ? POS_BASE_DUTY + correction[ch]
						       : -POS_BASE_DUTY + correction[ch];
			actual_duty[ch] = motor_set_signed_duty(ch, command);
		}
		work_cycles = rdcycle64() - start;
		if (work_cycles < work_min) work_min = work_cycles;
		if (work_cycles > work_max) work_max = work_cycles;
		if ((tick % TRACE_INTERVAL) == 0 && trace_count < TRACE_MAX) {
			trace_t *t = &traces[trace_count++];
			t->tick = tick;
			for (ch = 0; ch < MOTOR_NCH; ch++) {
				t->pos[ch] = pos[ch]; t->error[ch] = pos_error[ch];
				t->speed[ch] = speed[ch]; t->speed_cmd[ch] = (long)speed_cmd[ch];
				t->duty[ch] = actual_duty[ch];
			}
		}
		clock_gettime(CLOCK_MONOTONIC, &now);
		if (timespec_at_or_after(&now, &deadline))
			overruns++;
		else
			while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, NULL) == EINTR &&
			       !stop_requested) { }
		timespec_add_ns(&deadline, 1000000000L / POS_HZ);
	}

	motors_off();
	for (lane = 0; lane < trace_count; lane++) {
		trace_t *t = &traces[lane];
		for (ch = 0; ch < MOTOR_NCH; ch++)
			printf("  t=%lu.%03lu ch%u pos=%ld goal=%ld err=%ld speed=%ld cmd=%ld duty=%ld\n",
			       t->tick / POS_HZ, t->tick % POS_HZ, ch, t->pos[ch], goal_pos[ch],
			       t->error[ch], t->speed[ch], t->speed_cmd[ch], t->duty[ch]);
	}
	if (kernel_min == ~(uint64_t)0)
		kernel_min = work_min = 0;
	printf("%s dual position %s: ticks=%lu (%lu ms), scheduler overruns=%lu\n",
	       mode_name[mode], within_mask == (1u << MOTOR_NCH) - 1u ? "reached" :
	       (stop_requested ? "stopped" : "timeout"), tick, tick * 1000UL / POS_HZ, overruns);
	for (ch = 0; ch < MOTOR_NCH; ch++)
		printf("  ch%u pos=%ld goal=%ld err=%ld %s\n", ch, pos[ch], goal_pos[ch],
		       pos_error[ch], within_mask & (1u << ch) ? "reached" : "not reached");
	printf("PID kernel min/max=%lu/%lu cyc, loop work min/max=%lu/%lu cyc\n",
	       (unsigned long)kernel_min, (unsigned long)kernel_max,
	       (unsigned long)work_min, (unsigned long)work_max);
	return within_mask == (1u << MOTOR_NCH) - 1u ? 0 : 1;
}

static int run_constant_duty_position(int argc, char **argv)
{
	unsigned ch, lane;
	unsigned long secs = POS_DEFAULT_SECS, tick, ticks, overruns = 0, trace_count = 0;
	long delta[MOTOR_NCH], start_pos[MOTOR_NCH], goal_pos[MOTOR_NCH];
	double delta_degrees[MOTOR_NCH];
	long pos[MOTOR_NCH] = { 0, 0 }, pos_error[MOTOR_NCH] = { 0, 0 };
	long speed_history[MOTOR_NCH][POS_SPEED_WINDOW_TICKS];
	long speed[MOTOR_NCH] = { 0, 0 }, actual_duty[MOTOR_NCH] = { 0, 0 };
	unsigned disabled_mask = 0, reached_mask = 0, within_mask = 0;
	struct timespec deadline, now;

	if (argc < 2 || argc > 3 ||
	    parse_degrees(argv[0], &delta_degrees[0]) != 0 ||
	    parse_degrees(argv[1], &delta_degrees[1]) != 0 ||
	    degrees_to_counts(delta_degrees[0], &delta[0]) != 0 ||
	    degrees_to_counts(delta_degrees[1], &delta[1]) != 0) {
		fprintf(stderr, "usage: motorctl <deg0> <deg1> [sec]\n");
		fprintf(stderr, "degrees must be finite and fit in signed 32-bit encoder counts\n");
		return 2;
	}
	if (argc == 3) {
		long parsed_secs;
		if (parse_long(argv[2], 1, POS_MAX_SECS, &parsed_secs) != 0) {
			fprintf(stderr, "seconds must be 1..%lu\n", POS_MAX_SECS);
			return 2;
		}
		secs = (unsigned long)parsed_secs;
	}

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

	printf("constant-duty dual position (no PID): timeout=%lu s, monitor=%lu Hz\n",
	       secs, POS_HZ);
	printf("encoder scale: %lu counts/output rev (%.4f deg/count)\n",
	       (unsigned long)COUNTS_PER_OUTPUT_REV,
	       360.0 / (double)COUNTS_PER_OUTPUT_REV);
	for (ch = 0; ch < MOTOR_NCH; ch++)
		printf("  ch%u start=%ld goal=%ld delta=%.3f deg (%ld counts)\n", ch,
		       start_pos[ch], goal_pos[ch], delta_degrees[ch], delta[ch]);
	printf("constant duty=%ld (%.1f%% PWM); encoder is used only to stop at the target\n",
	       (long)POS_BASE_DUTY, 100.0 * POS_BASE_DUTY / (double)DEFAULT_PERIOD);
	printf("Ctrl-C stops both motors.\n");
	fflush(stdout);

	for (ch = 0; ch < MOTOR_NCH; ch++) {
		if (disabled_mask & (1u << ch))
			continue;
		actual_duty[ch] = motor_set_signed_duty(ch,
			delta[ch] > 0 ? POS_BASE_DUTY : -POS_BASE_DUTY);
	}

	stop_requested = 0;
	clock_gettime(CLOCK_MONOTONIC, &deadline);
	timespec_add_ns(&deadline, 1000000000L / POS_HZ);
	ticks = secs * POS_HZ;
	for (tick = 0; tick < ticks && !stop_requested; tick++) {
		unsigned long history_index = tick % POS_SPEED_WINDOW_TICKS;
		unsigned long speed_window_count = tick + 1;
		within_mask = disabled_mask | reached_mask;
		if (speed_window_count > POS_SPEED_WINDOW_TICKS)
			speed_window_count = POS_SPEED_WINDOW_TICKS;

		for (ch = 0; ch < MOTOR_NCH; ch++) {
			long old_pos;
			pos[ch] = (int32_t)MREG(ch, M_ENCPOS);
			old_pos = speed_history[ch][history_index];
			speed_history[ch][history_index] = pos[ch];
			speed[ch] = (long)(int32_t)((uint32_t)pos[ch] - (uint32_t)old_pos);
			speed[ch] = speed[ch] * (long)POS_HZ / (long)speed_window_count;
			pos_error[ch] = (long)(int32_t)((uint32_t)goal_pos[ch] - (uint32_t)pos[ch]);
			if ((delta[ch] > 0 && pos[ch] >= goal_pos[ch] - POS_TOLERANCE) ||
			    (delta[ch] < 0 && pos[ch] <= goal_pos[ch] + POS_TOLERANCE)) {
				reached_mask |= 1u << ch;
				within_mask |= 1u << ch;
			}
			if (within_mask & (1u << ch)) {
				MREG(ch, M_DUTY) = 0;
				MREG(ch, M_CTRL) = 0;
				actual_duty[ch] = 0;
			}
		}
		if (within_mask == (1u << MOTOR_NCH) - 1u)
			break;

		if ((tick % TRACE_INTERVAL) == 0 && trace_count < TRACE_MAX) {
			trace_t *t = &traces[trace_count++];
			t->tick = tick;
			for (ch = 0; ch < MOTOR_NCH; ch++) {
				t->pos[ch] = pos[ch]; t->error[ch] = pos_error[ch];
				t->speed[ch] = speed[ch]; t->speed_cmd[ch] = 0;
				t->duty[ch] = actual_duty[ch];
			}
		}
		clock_gettime(CLOCK_MONOTONIC, &now);
		if (timespec_at_or_after(&now, &deadline))
			overruns++;
		else
			while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, NULL) == EINTR &&
			       !stop_requested) { }
		timespec_add_ns(&deadline, 1000000000L / POS_HZ);
	}

	motors_off();
	for (lane = 0; lane < trace_count; lane++) {
		trace_t *t = &traces[lane];
		for (ch = 0; ch < MOTOR_NCH; ch++)
			printf("  t=%lu.%03lu ch%u pos=%ld goal=%ld err=%ld speed=%ld duty=%ld\n",
			       t->tick / POS_HZ, t->tick % POS_HZ, ch, t->pos[ch], goal_pos[ch],
			       t->error[ch], t->speed[ch], t->duty[ch]);
	}
	printf("constant-duty dual position %s: ticks=%lu (%lu ms), scheduler overruns=%lu\n",
	       within_mask == (1u << MOTOR_NCH) - 1u ? "reached" :
	       (stop_requested ? "stopped" : "timeout"), tick, tick * 1000UL / POS_HZ, overruns);
	for (ch = 0; ch < MOTOR_NCH; ch++)
		printf("  ch%u pos=%ld goal=%ld err=%ld %s\n", ch, pos[ch], goal_pos[ch],
		       pos_error[ch], within_mask & (1u << ch) ? "reached" : "not reached");
	return within_mask == (1u << MOTOR_NCH) - 1u ? 0 : 1;
}

static void skew_controllers_init(double kp, double ki, double kd)
{
	unsigned long lane;

	memset(skew_acts, 0, sizeof(skew_acts));
	memset(skew_sp, 0, sizeof(skew_sp));
	memset(skew_cp, 0, sizeof(skew_cp));
	memset(skew_kp, 0, sizeof(skew_kp));
	memset(skew_ki, 0, sizeof(skew_ki));
	memset(skew_kd, 0, sizeof(skew_kd));
	memset(skew_ip, 0, sizeof(skew_ip));
	memset(skew_ep, 0, sizeof(skew_ep));
	memset(skew_out, 0, sizeof(skew_out));
	for (lane = 0; lane < SKEW_CONTROLLERS; lane++) {
		skew_acts[lane].kp = kp;
		skew_acts[lane].ki = ki;
		skew_acts[lane].kd = kd;
		skew_kp[lane] = kp;
		skew_ki[lane] = ki;
		skew_kd[lane] = kd;
	}
}

static void skew_set_inputs(long ch0_speed, long ch1_speed, unsigned long tick)
{
	unsigned long lane;

	for (lane = 0; lane < SKEW_CONTROLLERS; lane++) {
		double current;
		if (lane == 0)
			current = (double)ch0_speed;
		else if (lane == SKEW_CONTROLLERS - 1)
			current = (double)ch1_speed;
		else
			current = 120.0 + (double)((lane * 17UL + tick * 3UL) % 80UL);
		skew_acts[lane].sp = SKEW_SPEED_CPS;
		skew_acts[lane].cp = current;
		skew_sp[lane] = SKEW_SPEED_CPS;
		skew_cp[lane] = current;
	}
}

static int run_skew(enum pid_mode mode, int argc, char **argv)
{
	static const double dt = 1.0 / (double)POS_HZ;
	const double kp = 1.0, ki = 10.0, kd = 0.001;
	unsigned ch, lane;
	unsigned long secs = SKEW_DEFAULT_SECS, tick, ticks, overruns = 0, samples = 0;
	long pos[MOTOR_NCH] = { 0, 0 }, speed[MOTOR_NCH] = { 0, 0 };
	long speed_history[MOTOR_NCH][POS_SPEED_WINDOW_TICKS];
	long duty[MOTOR_NCH] = { 0, 0 };
	uint64_t skew_min = ~(uint64_t)0, skew_max = 0, skew_sum = 0;
	uint64_t batch_min = ~(uint64_t)0, batch_max = 0, batch_sum = 0;
	struct timespec deadline, now;

	if (argc > 2) {
		fprintf(stderr, "usage: motorctl skew <sx|vx|cx> [sec]\n");
		return 2;
	}
	if (argc == 2) {
		long parsed_secs;
		if (parse_long(argv[1], 1, POS_MAX_SECS, &parsed_secs) != 0) {
			fprintf(stderr, "seconds must be 1..%lu\n", POS_MAX_SECS);
			return 2;
		}
		secs = (unsigned long)parsed_secs;
	}

	skew_controllers_init(kp, ki, kd);
	for (ch = 0; ch < MOTOR_NCH; ch++) {
		pos[ch] = (int32_t)MREG(ch, M_ENCPOS);
		for (lane = 0; lane < POS_SPEED_WINDOW_TICKS; lane++)
			speed_history[ch][lane] = pos[ch];
		MREG(ch, M_PERIOD) = DEFAULT_PERIOD;
		MREG(ch, M_DUTY) = 0;
		MREG(ch, M_CTRL) = 0;
	}

	printf("%s 32-controller PID skew: %lu Hz for %lu s\n",
	       mode_name[mode], POS_HZ, secs);
	printf("  index 0 = physical ch0, index 1..30 = virtual RAM controllers, index 31 = physical ch1\n");
	if (mode == PID_CUSTOM)
		printf("  VFPID processes PID[0..31] in one instruction, then writes ch0 and ch1 duty\n");
	else
		printf("  ch0 duty is written after its first compute batch; ch1 duty after the batch containing PID[31]\n");
	printf("  physical outputs are clamped forward so both PWM probes remain on IN1\n");
	printf("  setpoint=%.0f counts/s, gains Kp=1000 Ki=10000 Kd=1 milli-units\n",
	       SKEW_SPEED_CPS);
	printf("Ctrl-C stops both motors.\n");
	fflush(stdout);

	stop_requested = 0;
	clock_gettime(CLOCK_MONOTONIC, &deadline);
	timespec_add_ns(&deadline, 1000000000L / POS_HZ);
	ticks = secs * POS_HZ;
	for (tick = 0; tick < ticks && !stop_requested; tick++) {
		unsigned long history_index = tick % POS_SPEED_WINDOW_TICKS;
		unsigned long speed_window_count = tick + 1;
		uint64_t batch_start, first_dispatch, last_dispatch, dispatch_cycles, batch_cycles;

		if (speed_window_count > POS_SPEED_WINDOW_TICKS)
			speed_window_count = POS_SPEED_WINDOW_TICKS;
		for (ch = 0; ch < MOTOR_NCH; ch++) {
			long old_pos;
			pos[ch] = (int32_t)MREG(ch, M_ENCPOS);
			old_pos = speed_history[ch][history_index];
			speed_history[ch][history_index] = pos[ch];
			speed[ch] = (long)(int32_t)((uint32_t)pos[ch] - (uint32_t)old_pos);
			speed[ch] = speed[ch] * (long)POS_HZ / (long)speed_window_count;
		}
		skew_set_inputs(speed[0], speed[1], tick);

		batch_start = rdcycle64();
		switch (mode) {
		case PID_SCALAR:
			scalar_pid(&skew_acts[0], dt);
			duty[0] = motor_set_forward_duty(0, POS_BASE_DUTY + skew_acts[0].out);
			first_dispatch = rdcycle64();
			for (lane = 1; lane < SKEW_CONTROLLERS - 1; lane++)
				scalar_pid(&skew_acts[lane], dt);
			scalar_pid(&skew_acts[SKEW_CONTROLLERS - 1], dt);
			duty[1] = motor_set_forward_duty(1,
				POS_BASE_DUTY + skew_acts[SKEW_CONTROLLERS - 1].out);
			break;
		case PID_RVV:
			rvv_pid_arrays(SKEW_RVV_LANES, skew_sp, skew_cp, skew_kp, skew_ki,
				       skew_kd, skew_ip, skew_ep, skew_out, &dt);
			duty[0] = motor_set_forward_duty(0, POS_BASE_DUTY + skew_out[0]);
			first_dispatch = rdcycle64();
			for (lane = SKEW_RVV_LANES;
			     lane < SKEW_CONTROLLERS;
			     lane += SKEW_RVV_LANES)
				rvv_pid_arrays(SKEW_RVV_LANES, skew_sp + lane, skew_cp + lane,
					       skew_kp + lane, skew_ki + lane, skew_kd + lane,
					       skew_ip + lane, skew_ep + lane, skew_out + lane, &dt);
			duty[1] = motor_set_forward_duty(1,
				POS_BASE_DUTY + skew_out[SKEW_CONTROLLERS - 1]);
			break;
		case PID_CUSTOM:
			vfpid32(skew_acts, &dt);
			duty[0] = motor_set_forward_duty(0, POS_BASE_DUTY + skew_acts[0].out);
			first_dispatch = rdcycle64();
			duty[1] = motor_set_forward_duty(1,
				POS_BASE_DUTY + skew_acts[SKEW_CONTROLLERS - 1].out);
			break;
		}
		last_dispatch = rdcycle64();
		dispatch_cycles = last_dispatch - first_dispatch;
		batch_cycles = last_dispatch - batch_start;
		if (dispatch_cycles < skew_min) skew_min = dispatch_cycles;
		if (dispatch_cycles > skew_max) skew_max = dispatch_cycles;
		if (batch_cycles < batch_min) batch_min = batch_cycles;
		if (batch_cycles > batch_max) batch_max = batch_cycles;
		skew_sum += dispatch_cycles;
		batch_sum += batch_cycles;
		samples++;

		clock_gettime(CLOCK_MONOTONIC, &now);
		if (timespec_at_or_after(&now, &deadline))
			overruns++;
		else
			while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, NULL) == EINTR &&
			       !stop_requested) { }
		timespec_add_ns(&deadline, 1000000000L / POS_HZ);
	}

	motors_off();
	if (samples == 0) {
		puts("no skew samples collected");
		return 1;
	}
	printf("%s skew samples=%lu, scheduler overruns=%lu\n",
	       mode_name[mode], samples, overruns);
	printf("  ch0 duty=%ld, ch1 duty=%ld at final sample\n", duty[0], duty[1]);
	printf("  ch0-to-ch1 dispatch skew: min/avg/max=%lu/%.1f/%lu cycles (%.3f/%.3f/%.3f us)\n",
	       (unsigned long)skew_min, (double)skew_sum / (double)samples,
	       (unsigned long)skew_max, 1000000.0 * (double)skew_min / (double)CPU_HZ,
	       1000000.0 * ((double)skew_sum / (double)samples) / (double)CPU_HZ,
	       1000000.0 * (double)skew_max / (double)CPU_HZ);
	printf("  full batch (PID[0] through ch1 write): min/avg/max=%lu/%.1f/%lu cycles\n",
	       (unsigned long)batch_min, (double)batch_sum / (double)samples,
	       (unsigned long)batch_max);
	return 0;
}

static void show_status(void)
{
	unsigned ch;
	printf("ch  en dir     duty   period   pwmcnt   encpos\n");
	for (ch = 0; ch < MOTOR_NCH; ch++) {
		uint32_t ctrl = MREG(ch, M_CTRL);
		printf("%2u  %2u %3u %8u %8u %8u %8d\n", ch, ctrl & CTRL_EN,
		       (ctrl & CTRL_DIR) >> 1, MREG(ch, M_DUTY), MREG(ch, M_PERIOD),
		       MREG(ch, M_COUNT), (int32_t)MREG(ch, M_ENCPOS));
	}
}

static void usage(FILE *stream)
{
	fprintf(stream,
		"usage:\n"
		"  motorctl <deg0> <deg1> [sec]                 (constant duty, no PID)\n"
		"  motorctl skew <sx|vx|cx> [sec]               (32-controller dispatch skew)\n"
		"  sx <deg0> <deg1> [sec] [Kp_milli Ki_milli Kd_milli]\n"
		"  vx <deg0> <deg1> [sec] [Kp_milli Ki_milli Kd_milli]\n"
		"  cx <deg0> <deg1> [sec] [Kp_milli Ki_milli Kd_milli]\n"
		"  motorctl status | stop\n"
		"defaults: sec=10, Kp=1000, Ki=10000, Kd=1 milli-units\n"
		"degrees are relative output-shaft angles; + follows positive encoder count\n"
		"scale: %lu counts/output rev (11 PPR x 4x x nominal 103:1 gear)\n"
		"deg=0 disables that motor; all control modes run at 1 kHz\n",
		(unsigned long)COUNTS_PER_OUTPUT_REV);
}

static const char *program_basename(const char *path)
{
	const char *slash = strrchr(path, '/');
	return slash == NULL ? path : slash + 1;
}

int main(int argc, char **argv)
{
	const char *command = program_basename(argv[0]);
	enum pid_mode mode = PID_SCALAR;
	int position = 0, constant_duty_position = 0, skew = 0, rc = 0;
	if (strcmp(command, "sx") == 0) { mode = PID_SCALAR; position = 1; }
	else if (strcmp(command, "vx") == 0) { mode = PID_RVV; position = 1; }
	else if (strcmp(command, "cx") == 0) { mode = PID_CUSTOM; position = 1; }
	else if (argc >= 2 && strcmp(argv[1], "sx") == 0) {
		mode = PID_SCALAR; position = 1; argc--; argv++;
	} else if (argc >= 2 && strcmp(argv[1], "vx") == 0) {
		mode = PID_RVV; position = 1; argc--; argv++;
	} else if (argc >= 2 && strcmp(argv[1], "cx") == 0) {
		mode = PID_CUSTOM; position = 1; argc--; argv++;
	} else if (strcmp(command, "motorctl") == 0 && argc >= 3 &&
		   strcmp(argv[1], "skew") == 0) {
		if (strcmp(argv[2], "sx") == 0)
			mode = PID_SCALAR;
		else if (strcmp(argv[2], "vx") == 0)
			mode = PID_RVV;
		else if (strcmp(argv[2], "cx") == 0)
			mode = PID_CUSTOM;
		else {
			usage(stderr);
			return 2;
		}
		skew = 1;
	} else if (strcmp(command, "motorctl") == 0 && argc >= 3) {
		constant_duty_position = 1;
	}
	if (!position && !constant_duty_position && !skew && argc < 2) {
		usage(stderr);
		return 2;
	}
	if (map_motor() != 0)
		return 1;
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	if (position)
		rc = run_position(mode, argc - 1, argv + 1);
	else if (skew)
		rc = run_skew(mode, argc - 2, argv + 2);
	else if (constant_duty_position)
		rc = run_constant_duty_position(argc - 1, argv + 1);
	else if (strcmp(argv[1], "status") == 0)
		show_status();
	else if (strcmp(argv[1], "stop") == 0) {
		motors_off();
		puts("both motors stopped");
	} else {
		usage(stderr);
		rc = 2;
	}
	if (stop_requested)
		motors_off();
	unmap_motor();
	return rc;
}
