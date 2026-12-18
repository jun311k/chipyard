// 2채널 모터 최소 모니터 — 명령 5개.
//
// monitor.c 는 브링업·계측 도구라 명령이 많다(MMIO 가드, skew 측정, 스윕 등).
// 이 파일은 "두 모터를 굴린다" 하나만 하는 최소판이다. 핵심은 d 명령 —
// UART 한 줄로 두 채널 duty 를 함께 설정한다.
//
//   빌드:  make -C software/motor-baremetal MAIN=simple
//   대상:  RocketMotorBaremetalVCU118Config (VCU118, 75MHz, 2채널)
//
// 레지스터맵 (MotorControl.scala, base=0x4000, 채널 c 는 +c*0x20)
//   +0x00 CTRL   bit0=enable, bit1=direction
//   +0x04 DUTY   PWM high 클럭수
//   +0x08 PERIOD PWM 주기 (f_pwm = 75MHz / period)
//   +0x0C COUNT  RO, PWM 카운터
//   +0x10 ENCPOS RW, 엔코더 위치 (하네스 tie-off 라 지금은 항상 0)
//
// 출력은 전부 ASCII. 한글은 터미널 인코딩에 의존하고 폭이 2 라 표 정렬이 깨진다.

#include <stdint.h>

#include "uart.h"

#ifndef CPU_HZ
#define CPU_HZ 75000000UL
#endif

#ifndef MOTOR_BASE
#define MOTOR_BASE   0x4000UL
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

#define DEFAULT_PERIOD 5000     // 75MHz / 5000 = 15kHz

// ── 파싱 ────────────────────────────────────────────────────────────────

static const char *skip_ws(const char *s)
{
	while (*s == ' ' || *s == '\t')
		s++;
	return s;
}

// 10진수. "0x" 접두사면 16진수. 성공 시 1 과 함께 *pp 를 전진시킨다.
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

		if (c >= '0' && c <= '9')                     d = (unsigned)(c - '0');
		else if (base == 16 && c >= 'a' && c <= 'f')  d = (unsigned)(c - 'a' + 10);
		else if (base == 16 && c >= 'A' && c <= 'F')  d = (unsigned)(c - 'A' + 10);
		else break;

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

// ── 제어 루프 (c 명령) ──────────────────────────────────────────────────
//
// 1kHz 제어 주기로 축 n개를 순차 처리한다. 매 주기:
//
//   축 0        : ENCPOS 읽기 → 각도 변환 → PID → ch0 DUTY 쓰기   ← 첫 모터 엣지
//   축 1..n-2   : ENCPOS 읽기 → 각도 변환 → PID                   ← 이 시간이 skew
//   축 n-1      : ENCPOS 읽기 → 각도 변환 → PID → ch1 DUTY 쓰기   ← 마지막 모터 엣지
//   남은 시간 대기 (1ms 채우기)
//
// 엣지가 깨끗하게 나오는 이유:
//   매 주기 setpoint 부호를 뒤집는다. 오차가 크므로 PID 출력이 0 또는 period 로
//   포화되고, 그러면 duty 가 "진짜 PID 출력"이면서도 핀은 단일 엣지가 된다.
//   (큰 스텝 명령에 제어기가 100%/0% 를 때리는 실제 동작 그대로다)
//
// ★ 상승과 하강 둘 다 순차로 찍힌다. 하강 엣지를 재라 —
//   레벨시프터 특성상 상승에는 프로브 용량으로 인한 수 us 계통 오차가 붙지만
//   하강은 FPGA 가 능동 구동해서 오차가 거의 0 이다. 두 엣지의 차이가 곧 그 오차라
//   자체 점검도 된다.

typedef struct {
	float sp, cp, kp, ki, kd, i_prev, e_prev, out;
} axis_t;

#define CTRL_NAXES  32          // 상태 배열 크기 (n 이 크면 순환)
#define CTRL_HZ     1000UL      // 제어 주기 1kHz
#define CTRL_DT     0.001f
#define TICK_TO_DEG 0.01f       // 틱 → 각도 (임의 스케일)
#define SP_MAG      10000.0f    // 출력이 확실히 포화되도록 크게

static axis_t ctrl_axes[CTRL_NAXES];

static void ctrl_axes_init(void)
{
	unsigned i;

	for (i = 0; i < CTRL_NAXES; i++) {
		ctrl_axes[i].sp     = 0.0f;
		ctrl_axes[i].cp     = 0.0f;
		ctrl_axes[i].kp     = 1.5f;
		ctrl_axes[i].ki     = 0.2f;
		ctrl_axes[i].kd     = 0.05f;
		ctrl_axes[i].i_prev = 0.0f;
		ctrl_axes[i].e_prev = 0.0f;
		ctrl_axes[i].out    = 0.0f;
	}
}

static inline uint64_t rdmcycle(void)
{
	uint64_t x;
	__asm__ __volatile__ ("csrr %0, mcycle" : "=r" (x));
	return x;
}

// 축 하나의 제어 루프 한 스텝.
//   rd_ch : ENCPOS 를 읽을 실제 채널 (0/1)
//   wr_ch : DUTY 를 쓸 실제 채널. -1 이면 쓰지 않음 (중간 가상 축)
static void axis_step(unsigned rd_ch, int wr_ch, float sp, axis_t *a)
{
	int32_t pos = (int32_t)MREG(rd_ch, M_ENCPOS);   // ① MMIO 읽기 (블로킹)
	float e, i, d, o;

	a->cp = (float)pos * TICK_TO_DEG;               // ② 틱 → 각도
	a->sp = sp;

	e = a->sp - a->cp;                              // ③ PID
	i = a->i_prev + e * CTRL_DT;
	d = (e - a->e_prev) * (1.0f / CTRL_DT);
	o = a->kp * e + a->ki * i + a->kd * d;
	a->i_prev = i;
	a->e_prev = e;
	a->out    = o;

	if (wr_ch >= 0) {                               // ④ duty 쓰기 (실물 축만)
		if (o < 0.0f)                       o = 0.0f;
		if (o > (float)DEFAULT_PERIOD)      o = (float)DEFAULT_PERIOD;
		MREG((unsigned)wr_ch, M_DUTY) = (uint32_t)o;
	}
}

static void cmd_ctrl(const char *p)
{
	const unsigned long period_cyc = CPU_HZ / CTRL_HZ;       // 75,000 = 1ms
	const unsigned long iters      = 5UL * CTRL_HZ;          // 5초
	unsigned long n = 64;
	unsigned long it, i, overrun = 0;
	uint64_t skew_min = ~(uint64_t)0;
	unsigned c;

	if (parse_num(&p, &n)) {
		if (n < 2)           n = 2;
		if (n > 100000UL)    n = 100000UL;
	}

	ctrl_axes_init();

	// 양쪽 켜두고 LOW 에서 시작. 이후 duty 는 PID 출력이 결정한다.
	for (c = 0; c < MOTOR_NCH; c++) {
		MREG(c, M_PERIOD) = DEFAULT_PERIOD;
		MREG(c, M_DUTY)   = 0;
		MREG(c, M_CTRL)   = CTRL_EN;
	}

	kprintf("  1kHz control loop, %lu axes, %lu cycles (~5 s)\r\n", n, iters);
	kprintf("  ch0 = first axis (rises first), ch1 = last axis (rises last)\r\n");
	kprintf("  measure the FALLING edges -- rising has probe offset\r\n");
	kprintf("  keep L298N power (VMS) connected. capture NOW.\r\n  ");

	for (it = 0; it < iters; it++) {
		uint64_t t_start = rdmcycle();
		uint64_t t0, t1, el;
		// 매 주기 부호를 뒤집어 출력이 period/0 으로 번갈아 포화되게 한다
		float sp = (it & 1UL) ? SP_MAG : -SP_MAG;

		t0 = rdmcycle();
		axis_step(0, 0, sp, &ctrl_axes[0]);              // 첫 모터

		for (i = 1; i + 1 < n; i++)                      // 중간 가상 축
			axis_step((unsigned)(i & 1UL), -1, sp,
				  &ctrl_axes[i % CTRL_NAXES]);

		axis_step(1, 1, sp, &ctrl_axes[(n - 1) % CTRL_NAXES]);   // 마지막 모터
		t1 = rdmcycle();

		if (t1 - t0 < skew_min)
			skew_min = t1 - t0;

		el = rdmcycle() - t_start;
		if (el > period_cyc)
			overrun++;                               // 주기를 넘김
		else
			while (rdmcycle() - t_start < period_cyc)
				;                                // 1ms 채우기

		if ((it % CTRL_HZ) == 0)
			kputc('.');                              // 초당 한 개
	}

	for (c = 0; c < MOTOR_NCH; c++)
		MREG(c, M_CTRL) = 0;

	kprintf("\r\n  done: %lu cycles, overruns=%lu\r\n", it, overrun);
	kprintf("  skew(ch0->ch1) = %lu cyc = %lu ns  (%lu ns/axis)\r\n",
		(unsigned long)skew_min,
		(unsigned long)(skew_min * 1000000000ULL / CPU_HZ),
		(unsigned long)(skew_min * 1000000000ULL / CPU_HZ / (n - 1)));
}

// ── 명령 ────────────────────────────────────────────────────────────────

static void all_stop(void)
{
	unsigned c;

	for (c = 0; c < MOTOR_NCH; c++)
		MREG(c, M_CTRL) = 0;
}

// 두 채널 duty 를 함께 설정한다. 이 파일의 존재 이유.
// 버스에는 순차로 나가지만 (ch0 먼저, ch1 나중) 명령은 하나다.
static void set_duty_all(unsigned long v)
{
	unsigned c;

	for (c = 0; c < MOTOR_NCH; c++)
		MREG(c, M_DUTY) = (uint32_t)v;
}

static void show(void)
{
	unsigned c;

	kprintf("  ch  en dir     duty   period   pwmcnt   encpos\r\n");
	for (c = 0; c < MOTOR_NCH; c++) {
		uint32_t ctrl = MREG(c, M_CTRL);

		kprintf("  %2u  %2u %3u %8u %8u %8u %8d\r\n",
			c,
			ctrl & CTRL_EN,
			(ctrl & CTRL_DIR) >> 1,
			MREG(c, M_DUTY),
			MREG(c, M_PERIOD),
			MREG(c, M_COUNT),
			(int32_t)MREG(c, M_ENCPOS));
	}
}

static void help(void)
{
	kprintf("  d <val>   set DUTY on BOTH channels (0..period)\r\n");
	kprintf("  p <val>   set PERIOD on both  (f_pwm = %lu / val)\r\n",
		(unsigned long)CPU_HZ);
	kprintf("  e [dir]   run both  (dir 0=forward, 1=reverse; default 0)\r\n");
	kprintf("  o         stop both\r\n");
	kprintf("  i         status\r\n");
	kprintf("  c [n]     1kHz control loop, n axes (default 64), ~5 s\r\n");
	kprintf("            enc read + PID + duty write; ch0 first, ch1 last\r\n");
}

static void handle(const char *p)
{
	unsigned long v;
	unsigned c;
	char cmd;

	p = skip_ws(p);
	cmd = *p;
	if (cmd == '\0')
		return;
	p++;

	switch (cmd) {
	case '?':
	case 'h':
		help();
		break;

	case 'i':
		show();
		break;

	case 'd':
		if (!parse_num(&p, &v)) {
			kprintf("  ! usage: d <val>\r\n");
			break;
		}
		set_duty_all(v);
		kprintf("  duty=%lu on both channels\r\n", v);
		break;

	case 'p':
		if (!parse_num(&p, &v) || v < 2) {
			kprintf("  ! usage: p <val>  (>= 2)\r\n");
			break;
		}
		for (c = 0; c < MOTOR_NCH; c++)
			MREG(c, M_PERIOD) = (uint32_t)v;
		kprintf("  period=%lu -> f_pwm %lu Hz\r\n", v, (unsigned long)CPU_HZ / v);
		break;

	case 'e':
		if (!parse_num(&p, &v))
			v = 0;                          // 인자 없으면 정방향
		for (c = 0; c < MOTOR_NCH; c++)
			MREG(c, M_CTRL) = CTRL_EN | (v ? CTRL_DIR : 0);
		kprintf("  RUN both  dir=%u duty=%u period=%u\r\n",
			v ? 1u : 0u, MREG(0, M_DUTY), MREG(0, M_PERIOD));
		break;

	case 'o':
		all_stop();
		kprintf("  STOP both\r\n");
		break;

	case 'c':
		cmd_ctrl(p);
		break;

	default:
		kprintf("  ! unknown '%c' (? for help)\r\n", cmd);
		break;
	}
}

// ── 라인 입력 ───────────────────────────────────────────────────────────

static void readline(char *buf, int max)
{
	int n = 0;

	for (;;) {
		int c = kgetc();

		if (c == '\r' || c == '\n') {
			kputs("\r\n");
			break;
		}
		if (c == 0x7f || c == 0x08) {           // BS / DEL
			if (n > 0) {
				n--;
				kputs("\b \b");
			}
			continue;
		}
		if (c < 0x20 || c > 0x7e)               // 그 외 제어문자는 버린다
			continue;
		if (n < max - 1) {
			buf[n++] = (char)c;
			kputc((char)c);
		}
	}
	buf[n] = '\0';
}

// ── main ────────────────────────────────────────────────────────────────

static char line[64];

int main(void)
{
	unsigned c;

	uart_init();

	// 부팅 직후 무조건 정지 상태에서 시작한다
	all_stop();
	for (c = 0; c < MOTOR_NCH; c++)
		MREG(c, M_PERIOD) = DEFAULT_PERIOD;

	kprintf("\r\n=== motor simple monitor ===\r\n");
	kprintf("  motor@0x%lx  %d ch  stride 0x%lx\r\n",
		MOTOR_BASE, MOTOR_NCH, MOTOR_STRIDE);
	kprintf("  cpu %lu Hz, period %d -> f_pwm %lu Hz\r\n",
		(unsigned long)CPU_HZ, DEFAULT_PERIOD,
		(unsigned long)CPU_HZ / DEFAULT_PERIOD);
	kprintf("  both channels stopped. '?' for help.\r\n");

	for (;;) {
		kprintf("motor> ");
		readline(line, (int)sizeof(line));
		handle(line);
	}
}
