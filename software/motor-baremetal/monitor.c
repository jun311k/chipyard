// L298N 모터 MMIO peripheral — 베어메탈 UART 모니터
// 대상 config: RocketMotorBaremetalVCU118Config (VCU118, 75MHz, 2채널 개루프)
//
// 왜 모니터인가:
//   SD 로 프로그램을 올리는 구조라 C 를 고칠 때마다 SD 를 뽑아 dd 하고 다시 꽂아야 한다.
//   실물 브링업의 대부분은 "얼마나 세게 줘야 도는가"를 찾는 값 탐색이므로,
//   값을 시리얼로 바꿀 수 있으면 SD 를 다시 굽지 않아도 된다.
//
// 레지스터맵 (MotorControl.scala, base=0x4000, 채널 c 는 +c*0x20)
//   +0x00 CTRL    bit0=enable, bit1=direction
//   +0x04 DUTY    PWM high 클럭수
//   +0x08 PERIOD  PWM 주기 클럭수 (f_pwm = pbus_clk / period)
//   +0x0C COUNT   RO, PWM 카운터
//   +0x10 ENCPOS  RW, 쿼드러처 position (2026-09-03 이후 비트스트림은 J53.5~8 의
//                 엔코더 A/B 가 실제로 들어온다. 예전 tie-off 비트스트림이면 항상 0)
//
// 출력은 전부 ASCII 로 유지한다. 한글은 시리얼 터미널 인코딩에 의존하고
// 폭이 2 라 아래 상태 테이블 정렬이 깨진다. 주석과 README 로만 한글을 쓴다.

#include <stdint.h>

#include "uart.h"

// WithFPGAFreq75MHz 기준. Makefile 에서 -DCPU_HZ 로 넘어온다.
// 틀려도 지연 길이만 어긋날 뿐 동작이 깨지지는 않는다.
#ifndef CPU_HZ
#define CPU_HZ 75000000UL
#endif

// 호스트 테스트에서 가짜 레지스터 배열을 가리키도록 덮어쓸 수 있게 해 둔다
// (test/ 참고). 타깃 빌드에서는 항상 0x4000.
#ifndef MOTOR_BASE
#define MOTOR_BASE   0x4000UL
#endif
#define MOTOR_STRIDE 0x20UL
#define MOTOR_NCH    2          // MotorParams.nChannels

#define M_CTRL   0x00
#define M_DUTY   0x04
#define M_PERIOD 0x08
#define M_COUNT  0x0C
#define M_ENCPOS 0x10

#define CTRL_EN  (1u << 0)
#define CTRL_DIR (1u << 1)

#define MREG(ch, off) \
	(*(volatile uint32_t *)(MOTOR_BASE + (unsigned long)(ch) * MOTOR_STRIDE + (off)))

#define DEFAULT_PERIOD 5000     // 75MHz / 5000 = 15kHz (MotorParams 기본값과 동일)
#define SWEEP_STEP_MS  800

// ── 시간 ────────────────────────────────────────────────────────────────
// CLINT mtime 대신 mcycle 을 쓴다. 코어가 실행 중이면 반드시 증가하므로
// RTC 틱 생성이 어떻든 여기서 멈출 일이 없다 (실패해도 지연 길이만 어긋난다).

#ifdef __riscv
static inline uint64_t rdmcycle(void)
{
	uint64_t x;
	__asm__ __volatile__ ("csrr %0, mcycle" : "=r" (x));
	return x;
}
#else
// 호스트 테스트 빌드용 대체. 호출할 때마다 0.1ms 어치씩 흘려보낸다.
//
// 증분이 너무 크면 짧은 지연(예: 2ms)이 rdmcycle 한 번으로 끝나버려서
// delay_ms_abortable 의 while 본문이 한 번도 안 돌고, 결국 kgetc_nb 가
// 호출되지 않는다 — 그러면 "중단 가능/불가"를 테스트로 구별할 수 없다.
// 0.1ms 면 2ms 지연이 20회 폴링되므로 중단 동작이 관측 가능해진다.
static inline uint64_t rdmcycle(void)
{
	static uint64_t t;
	t += CPU_HZ / 10000UL;
	return t;
}
#endif

// RX FIFO 에 남아 있는 문자를 전부 버린다.
//
// 명령을 입력한 Enter 의 잔여 문자가 남는 경우가 있다 — 터미널이 CR+LF 를 보내면
// readline 은 CR 에서 끊고 나오므로 LF 가 FIFO 에 남는다. 그 상태로 아래
// delay_ms_abortable 에 들어가면 첫 호출이 곧바로 "키 눌림"으로 판정해 루프가
// 한 바퀴도 못 돌고 끝난다.
//
// 2026-08-16: 이것 때문에 k 명령의 토글이 한 번도 실행되지 않았고,
// 로직 애널라이저에 파형이 전혀 잡히지 않았다. s(스윕)도 같은 증상이었다.
static void drain_input(void)
{
	while (kgetc_nb() >= 0)
		;
}

// 중단 불가 지연. 입력을 아예 보지 않으므로 잔여 문자나 라인 노이즈에 흔들리지 않는다.
static void delay_ms(unsigned long ms)
{
	uint64_t end = rdmcycle() + (uint64_t)ms * (CPU_HZ / 1000UL);

	while (rdmcycle() < end)
		;
}

// 대기 중 아무 키나 들어오면 1 을 반환하고 즉시 빠져나온다 (스윕 중단용).
// 부르기 전에 반드시 drain_input() 으로 잔여 입력을 비울 것.
static int delay_ms_abortable(unsigned ms)
{
	uint64_t end = rdmcycle() + (uint64_t)ms * (CPU_HZ / 1000UL);

	while (rdmcycle() < end)
		if (kgetc_nb() >= 0)
			return 1;
	return 0;
}

// ── 파싱 ────────────────────────────────────────────────────────────────

static const char *skip_ws(const char *s)
{
	while (*s == ' ' || *s == '\t')
		s++;
	return s;
}

// r/w 의 주소 전용. 항상 16진수로 읽는다 ("0x" 접두사는 붙여도 되고 말아도 된다).
//
// 2026-08-12 브링업에서 'r 4008' 을 쳤다가 보드가 멈췄다. parse_num 이 10진수로
// 읽어서 4008(=0xFA8) 이 됐고, 매핑 안 된 주소라 TileLink 응답이 영영 안 왔다.
// MMIO 주소를 10진수로 생각하는 사람은 없으니 여기서는 16진수가 기본이어야 한다.
static int parse_addr(const char **pp, unsigned long *out)
{
	const char *s = skip_ws(*pp);
	unsigned long v = 0;
	int any = 0;

	if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
		s += 2;
	for (;;) {
		char c = *s;
		unsigned d;

		if (c >= '0' && c <= '9')      d = (unsigned)(c - '0');
		else if (c >= 'a' && c <= 'f') d = (unsigned)(c - 'a' + 10);
		else if (c >= 'A' && c <= 'F') d = (unsigned)(c - 'A' + 10);
		else break;

		v = v * 16 + d;
		s++;
		any = 1;
	}
	if (!any)
		return 0;
	*pp = s;
	*out = v;
	return 1;
}

// 매핑된 MMIO 영역. 생성된 DTS 기준
// (chipyard.fpga.vcu118.VCU118FPGATestHarness.RocketMotorBaremetalVCU118Config).
// 여기 없는 주소를 읽으면 응답이 오지 않아 CPU 가 영구히 멈추고, 복구는 비트스트림
// 재프로그램뿐이다. 그래서 경고문이 아니라 실제로 막는다.
static const struct {
	unsigned long base, size;
	const char *name;
} mmio_map[] = {
	{ 0x00000000UL, 0x00001000UL, "debug"    },
	{ 0x00001000UL, 0x00001000UL, "bootaddr" },
	{ 0x00003000UL, 0x00001000UL, "errdev"   },
	{ 0x00004000UL, 0x00001000UL, "motor"    },
	{ 0x00010000UL, 0x00010000UL, "rom"      },
	{ 0x00100000UL, 0x00001000UL, "clkgate"  },
	{ 0x00110000UL, 0x00001000UL, "tilerst"  },
	{ 0x02000000UL, 0x00010000UL, "clint"    },
	{ 0x02010000UL, 0x00001000UL, "l2"       },
	{ 0x08000000UL, 0x00010000UL, "mem64k"   },
	{ 0x0c000000UL, 0x04000000UL, "plic"     },
	{ 0x64000000UL, 0x00001000UL, "uart"     },
	{ 0x64001000UL, 0x00001000UL, "spi"      },
	{ 0x80000000UL, 0x80000000UL, "dram"     },
};
#define MMIO_MAP_N ((int)(sizeof(mmio_map) / sizeof(mmio_map[0])))

// 매핑돼 있으면 영역 이름, 아니면 NULL.
static const char *addr_region(unsigned long a)
{
	int i;

	if (a & 3UL)                    // 32비트 접근은 4바이트 정렬이어야 한다
		return 0;
	for (i = 0; i < MMIO_MAP_N; i++)
		if (a >= mmio_map[i].base && a - mmio_map[i].base < mmio_map[i].size)
			return mmio_map[i].name;
	return 0;
}

static void print_mmio_map(void)
{
	int i;

	kprintf("  mapped regions:\r\n");
	for (i = 0; i < MMIO_MAP_N; i++)
		kprintf("    %-9s 0x%08lx .. 0x%08lx\r\n", mmio_map[i].name,
			mmio_map[i].base, mmio_map[i].base + mmio_map[i].size - 1);
}

// 10진수. "0x"/"0X" 접두사면 16진수. 성공 시 1 과 함께 *pp 를 전진시킨다.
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

// 부호 있는 수. 속도 목표(counts/tick)는 정/역 방향을 모두 표현해야 하므로
// 일반 설정값용 parse_num()과 분리한다.
static int parse_snum(const char **pp, long *out)
{
	const char *s = skip_ws(*pp);
	unsigned long v;
	int neg = 0;

	if (*s == '-') {
		neg = 1;
		s++;
	} else if (*s == '+') {
		s++;
	}
	if (!parse_num(&s, &v))
		return 0;
	// 이 모니터에서 쓰는 목표 범위는 훨씬 작지만, 캐스팅 전에 명시적으로 막는다.
	if (v > 2147483647UL + (unsigned long)neg)
		return 0;
	*out = neg ? -(long)v : (long)v;
	*pp = s;
	return 1;
}

static int parse_ch(const char **pp, unsigned *ch)
{
	unsigned long v;

	if (!parse_num(pp, &v)) {
		kprintf("  ! need channel 0..%d\r\n", MOTOR_NCH - 1);
		return 0;
	}
	if (v >= MOTOR_NCH) {
		kprintf("  ! ch %lu out of range (0..%d)\r\n", v, MOTOR_NCH - 1);
		return 0;
	}
	*ch = (unsigned)v;
	return 1;
}

// ── skew 측정 ───────────────────────────────────────────────────────────
//
// 순차 처리에서 "채널 간 갱신 시점이 얼마나 벌어지는가"를 잰다.
//
//     ch0 갱신 → 가상 축 n개의 PID 연산 → ch1 갱신
//
// 을 반복하면 두 IN1 핀(J53.1/J53.2)의 상승 엣지 간격이 곧 skew 다. 로직 애널라이저로
// 바깥에서 직접 관측할 수 있고, 소프트웨어에서도 mcycle 로 같이 잰다.
//
// duty 를 0 ↔ period 로 흔드는 이유: duty=period 면 IN1 이 계속 HIGH,
// duty=0 이면 계속 LOW 라서 "레지스터에 쓰는 순간"이 깨끗한 엣지 하나로 나온다.
// (PWM 파형이 아니라 단일 엣지여야 두 채널 간격을 커서로 잴 수 있다)
//
// 리눅스에서는 이 측정이 안 된다 — 스케줄러 지터가 여기서 재는 값보다 크다.
// 베어메탈로 옮긴 이유 중 하나가 이것이다.

typedef struct {
	float sp, cp, kp, ki, kd, i_prev, e_prev, out;
} axis_t;

#define SKEW_NAXES 64           // 가상 축 상태 배열 크기 (n 이 더 크면 순환한다)

static axis_t skew_axes[SKEW_NAXES];

// PID 한 스텝. VFPID 커스텀 명령의 기준 식과 같은, 샘플 단위의 단순 형태다.
// 시간 간격 보정은 넣지 않는다. Kp/Ki/Kd가 한 제어 주기당 단위를 모두 가진다.
static void pid_step(axis_t *a)
{
	float e = a->sp - a->cp;
	float i = a->i_prev + e;
	float d = e - a->e_prev;

	a->out    = a->kp * e + a->ki * i + a->kd * d;
	a->i_prev = i;
	a->e_prev = e;
	a->cp    += a->out * 0.0001f;   // 아주 단순한 플랜트. 상태가 흐르게 해서
					// 컴파일러가 루프를 없애지 못하게 한다
}

static void skew_axes_init(void)
{
	unsigned i;

	for (i = 0; i < SKEW_NAXES; i++) {
		skew_axes[i].sp     = 100.0f;
		skew_axes[i].cp     = 0.0f;
		skew_axes[i].kp     = 1.5f;
		skew_axes[i].ki     = 0.2f;
		skew_axes[i].kd     = 0.05f;
		skew_axes[i].i_prev = 0.0f;
		skew_axes[i].e_prev = 0.0f;
		skew_axes[i].out    = 0.0f;
	}
}

// ── 제어 루프 한 스텝을 세 층으로 분리해서 잰다 ─────────────────────────
//
// 지금까지 잰 것(A)은 순수 연산뿐이다. 진짜 제어 루프는 이렇다:
//
//     pos = MREG(ch, M_ENCPOS);      ① MMIO 읽기   ← A 에 없음
//     cp  = pos * TICK_TO_DEG;       ② 틱 → 각도   ← A 에 없음
//     PID(...)                       ③ 연산        ← A 가 잰 것
//     MREG(ch, M_DUTY) = out;        ④ MMIO 쓰기   ← A 에 없음
//
// ①이 중요하다. 쓰기는 posted(던지고 다음 명령) 지만 읽기는 블로킹이라
// TileLink 왕복이 통째로 드러난다. 모델 절편 12사이클에 쓰기 하나가 들어 있어
// 쓰기가 싸다는 건 확인됐지만, 읽기는 데이터가 없었다.
//
// 세 곡선의 기울기 차이가 "제어 루프 비용의 몇 %가 연산이고 몇 %가 버스인가" 를 준다.
//   B − A = MMIO 읽기 비용
//   C − B = MMIO 쓰기 비용
//
// 엔코더 모터가 없어도 유효하다 — ENCPOS 는 tie-off 라 값이 항상 0 이지만
// 버스 왕복 시간은 값과 무관하다.
//
// 모드마다 루프를 따로 쓴 이유: 안쪽에 if 를 두면 분기 비용이 측정에 섞인다.

#define TICK_TO_DEG 0.01f       // 임의 스케일. 값이 아니라 변환 비용만 재는 용도

// A) 연산만
static void pid_work(unsigned long n)
{
	unsigned long i;
	unsigned idx = 0;

	for (i = 0; i < n; i++) {
		pid_step(&skew_axes[idx]);
		if (++idx >= SKEW_NAXES)
			idx = 0;
	}
}

// B) MMIO 읽기 + 틱→각도 변환 + 연산
static void pid_work_rd(unsigned long n)
{
	unsigned long i;
	unsigned idx = 0;

	for (i = 0; i < n; i++) {
		// 실제 채널을 번갈아 읽는다 (주소가 매번 같으면 비현실적)
		int32_t pos = (int32_t)MREG(idx & 1u, M_ENCPOS);

		skew_axes[idx].cp = (float)pos * TICK_TO_DEG;
		pid_step(&skew_axes[idx]);
		if (++idx >= SKEW_NAXES)
			idx = 0;
	}
}

// C) 읽기 + 연산 + 쓰기 = 진짜 제어 루프 한 스텝
static void pid_work_rdwr(unsigned long n)
{
	unsigned long i;
	unsigned idx = 0;

	for (i = 0; i < n; i++) {
		unsigned ch = idx & 1u;
		int32_t pos = (int32_t)MREG(ch, M_ENCPOS);
		float out;

		skew_axes[idx].cp = (float)pos * TICK_TO_DEG;
		pid_step(&skew_axes[idx]);

		// 출력을 duty 로 되돌린다. 0..period 로 포화시켜 실제와 같은 경로를 탄다.
		out = skew_axes[idx].out;
		if (out < 0.0f)                     out = 0.0f;
		if (out > (float)DEFAULT_PERIOD)    out = (float)DEFAULT_PERIOD;
		MREG(ch, M_DUTY) = (uint32_t)out;

		if (++idx >= SKEW_NAXES)
			idx = 0;
	}
}

// 모드 선택. cmd_skew 가 파싱한 문자에 따라 위 셋 중 하나를 부른다.
enum { WORK_C = 0, WORK_RC, WORK_RCW };

static void work_dispatch(int mode, unsigned long n)
{
	switch (mode) {
	case WORK_RC:  pid_work_rd(n);   break;
	case WORK_RCW: pid_work_rdwr(n); break;
	default:       pid_work(n);      break;
	}
}

static const char *work_name(int mode)
{
	switch (mode) {
	case WORK_RC:  return "read+calc";
	case WORK_RCW: return "read+calc+write";
	default:       return "calc";
	}
}

static void cmd_skew(const char *p)
{
	unsigned long n = 0;
	uint64_t t0, t1, cyc;
	unsigned r, c;
	int mode = WORK_C;

	// 모드 문자 (선택):  k 64   /  k r 64   /  k w 64
	//   (없음) 연산만          — 지금까지 재던 것
	//   r      읽기 + 연산     — 차이가 MMIO 읽기 비용
	//   w      읽기 + 연산 + 쓰기 — 진짜 제어 루프 한 스텝
	p = skip_ws(p);
	if (*p == 'r' || *p == 'R') { mode = WORK_RC;  p++; }
	else if (*p == 'w' || *p == 'W') { mode = WORK_RCW; p++; }

	if (!parse_num(&p, &n))
		n = 0;                  // 인자 없으면 순수 2채널 skew

	skew_axes_init();

	// ── 핀이 실제로 움직이게 준비 ──
	//
	// RTL 은 pwm = (count < duty), in1 = enable & ~dir & pwm 이다 (MotorControl.scala).
	// (2026-09-03 부터 ENA 는 모듈 점퍼로 5V 고정, PWM 은 in1/in2 핀에 실린다.)
	// enable(CTRL bit0)이 0 이면 duty 를 뭘로 쓰든 핀이 LOW 에 머문다.
	// 2026-08-16 로직 애널라이저 측정에서 이걸 놓쳐 파형이 전부 0 으로 나왔다.
	//
	// enable 을 켜두고 duty 만 0 ↔ period 로 흔든다:
	//   duty=period → pwm 항상 참 → in1 계속 HIGH (정방향)
	//   duty=0      → pwm 항상 거짓 → in1 계속 LOW
	// 그래서 "레지스터에 쓰는 순간"이 깨끗한 엣지 하나로 나온다.
	//
	// ⚠ enable 이 켜져 있으므로 모터가 실제로 돈다 (HIGH 구간 40ms 동안 100%).
	//    신호만 보고 싶으면 L298N 의 모터 전원(VMS)을 빼면 된다 —
	//    IN1 핀은 FPGA 가 구동하므로 VMS 와 무관하게 토글한다.
	for (c = 0; c < MOTOR_NCH; c++) {
		MREG(c, M_PERIOD) = DEFAULT_PERIOD;
		MREG(c, M_DUTY)   = 0;          // LOW 에서 시작
		MREG(c, M_CTRL)   = CTRL_EN;    // enable ON, 정방향
	}

	// 1) 소프트웨어 측정 — 8회 재서 중앙값 대신 최소값을 쓴다
	//    (최소값이 방해 없는 순수 경로에 가장 가깝다)
	cyc = ~(uint64_t)0;
	for (r = 0; r < 8; r++) {
		t0 = rdmcycle();
		MREG(0, M_DUTY) = DEFAULT_PERIOD;
		work_dispatch(mode, n);
		t1 = rdmcycle();
		MREG(1, M_DUTY) = DEFAULT_PERIOD;
		if (t1 - t0 < cyc)
			cyc = t1 - t0;
		MREG(0, M_DUTY) = 0;
		MREG(1, M_DUTY) = 0;
	}

	kprintf("  mode=%s  ", work_name(mode));
	kprintf("axes=%lu  skew=%lu cyc", n, (unsigned long)cyc);
	// 사이클 -> ns. CPU_HZ 가 75MHz 면 1cyc = 13.33ns.
	kprintf("  = %lu ns", (unsigned long)(cyc * 1000000000ULL / CPU_HZ));
	kprintf("  (%lu %% of 1kHz period)\r\n",
		(unsigned long)(cyc * 100ULL * 1000ULL / CPU_HZ));
	kprintf("  sink=%ld\r\n", (long)(skew_axes[0].out * 1000.0f));

	// 2) 로직 애널라이저용 토글.
	//
	// ★ 중간에 멈출 수 없게 만들었다. 고정 횟수를 돌고 스스로 끝난다.
	//
	//   중단 가능하게 두면 잔여 입력·라인 노이즈·실수로 누른 키 하나로 조용히
	//   끝나버리는데, 그러면 CTRL=0 이 되어 핀이 LOW 로 고정된다. 로직 애널라이저
	//   쪽에서는 이게 "핀이 처음부터 안 움직인다"와 완전히 똑같이 보인다.
	//   2026-08-16 브링업에서 이 구분이 안 돼 반나절을 썼다.
	//
	//   그리고 반 주기를 40ms → 2ms 로 줄였다. 40ms 면 토글(80ms)과 skew(31us)의
	//   비가 2600:1 이라 한 화면에 같이 못 담아 확대·축소를 왕복해야 했다.
	//   2ms(주기 4ms)면 10ms 창에서 사각파가 보이고, 그 자리에서 100us 로
	//   확대하면 바로 skew 가 보인다.
	//
	// 단, 모드 w(읽기+연산+쓰기)는 안쪽 루프가 duty 를 계속 쓰므로 핀이 마구 흔들려
	// 엣지 측정이 불가능하다. 그 경우 파형 단계를 건너뛴다 — 쓸모없는 파형을 만들어
	// 놓고 "측정했다"고 착각하는 것보다 낫다.
	if (mode == WORK_RCW) {
		kprintf("  (scope phase skipped: mode 'w' writes duty inside the loop,\r\n");
		kprintf("   so the pin toggles continuously and edges are unmeasurable.\r\n");
		kprintf("   use the cycle count above; 'k' or 'k r' for waveforms.)\r\n");
	} else {
		const unsigned long half_ms = 2;
		const unsigned long secs    = 15;
		unsigned long cycles = secs * 1000UL / (2 * half_ms);   // 15s / 4ms = 3750
		unsigned long it;

		kprintf("  toggling %lu cycles over ~%lu s (cannot be interrupted)\r\n",
			cycles, secs);
		kprintf("  probe IN1(ch0)=J53.1 and IN1(ch1)=J53.2. capture NOW.\r\n");
		kprintf("  NOTE: motors run at 100%% during the HIGH phase.\r\n");
		kprintf("        keep L298N motor power (VMS) CONNECTED -- an unpowered\r\n");
		kprintf("        L298N clamps its inputs and the signal disappears.\r\n");
		kprintf("  ");

		for (it = 0; it < cycles; it++) {
			MREG(0, M_DUTY) = DEFAULT_PERIOD;   // ch0 상승 엣지
			work_dispatch(mode, n);
			MREG(1, M_DUTY) = DEFAULT_PERIOD;   // ch1 상승 엣지 <- n 만큼 늦음
			delay_ms(half_ms);
			MREG(0, M_DUTY) = 0;
			MREG(1, M_DUTY) = 0;
			delay_ms(half_ms);

			// heartbeat: 초당 한 개. 루프가 도는지 밖에서 눈으로 보인다.
			if ((it % (1000UL / (2 * half_ms))) == 0)
				kputc('.');
		}
		kprintf("\r\n  done: %lu cycles toggled.\r\n", it);
	}

	// stop_all 은 아래 명령 절에서 정의되므로 여기서는 직접 끈다.
	// n 은 위에서 축 수로 쓰였으므로 건드리지 않는다 (c 를 쓴다).
	for (c = 0; c < MOTOR_NCH; c++)
		MREG(c, M_CTRL) = 0;
}

// ── 명령 ────────────────────────────────────────────────────────────────

static void stop_all(void)
{
	unsigned c;

	for (c = 0; c < MOTOR_NCH; c++)
		MREG(c, M_CTRL) = 0;
}

static void show_status(void)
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
	kprintf("  (encoder A/B tied off in harness -> encpos stays 0)\r\n");
}

static void help(void)
{
	kprintf("  ?                this help\r\n");
	kprintf("  i                status of all channels\r\n");
	kprintf("  p <val>          set PERIOD on all channels (f_pwm = %lu / val)\r\n",
		(unsigned long)CPU_HZ);
	kprintf("  d <ch> <val>     set DUTY (0..period)\r\n");
	kprintf("  e <ch> <dir>     run: dir 0=forward 1=reverse\r\n");
	kprintf("  o [ch]           stop (no arg = all channels)\r\n");
	kprintf("  s <ch> <lo> <hi> <step>\r\n");
	kprintf("                   duty sweep; press any key when it starts turning\r\n");
	kprintf("  v <ch> <count/10ms> [sec]\r\n");
	kprintf("                   real encoder speed PID (default 5 s, max duty 50%%)\r\n");
	kprintf("  g [Kp Ki Kd]     show/set integer speed-PID gains (default 80 4 0)\r\n");
	kprintf("  r <addr>         raw 32-bit MMIO read   (addr is HEX: r 4000 == r 0x4000)\r\n");
	kprintf("  w <addr> <val>   raw 32-bit MMIO write\r\n");
	kprintf("  m                list mapped MMIO regions\r\n");
	kprintf("  k [mode] [n]     skew test: n virtual axes between ch0/ch1\r\n");
	kprintf("                   mode: (none)=calc  r=read+calc  w=read+calc+write\r\n");
	kprintf("                   r minus none = MMIO read cost per axis\r\n");
	kprintf("  note: r/w refuse unmapped addresses (they hang the bus).\r\n");
	kprintf("        'r!' / 'w!' force it anyway.\r\n");
}

// duty 를 lo 에서 hi 까지 올리며 "돌기 시작하는 지점"을 찾는다.
// 2026-07-13 실측에서 duty 50%% 로는 안 돌고 100%% 에서 돌았다 — 그 경계 탐색용.
static void cmd_sweep(const char *p)
{
	unsigned ch;
	unsigned long lo, hi, step, v;
	uint32_t period;
	int aborted = 0;

	if (!parse_ch(&p, &ch))
		return;
	if (!parse_num(&p, &lo) || !parse_num(&p, &hi) || !parse_num(&p, &step)) {
		kprintf("  ! usage: s <ch> <lo> <hi> <step>\r\n");
		return;
	}
	if (step == 0)
		step = 1;
	if (hi < lo) {
		kprintf("  ! need hi >= lo\r\n");
		return;
	}

	period = MREG(ch, M_PERIOD);
	if (hi > period)
		kprintf("  warn: hi %lu > period %u, duty saturates at period\r\n", hi, period);

	kprintf("  ch%u sweep %lu -> %lu step %lu, %d ms each\r\n",
		ch, lo, hi, step, SWEEP_STEP_MS);
	kprintf("  press any key to stop\r\n");

	MREG(ch, M_DUTY) = (uint32_t)lo;
	MREG(ch, M_CTRL) = CTRL_EN;            // 정회전으로 시작

	drain_input();          // 명령 Enter 의 잔여 문자를 버린다 (안 하면 즉시 중단)

	v = lo;
	for (;;) {
		MREG(ch, M_DUTY) = (uint32_t)v;
		kprintf("    duty=%6lu  (%3lu%%)\r\n", v, period ? v * 100UL / period : 0UL);
		if (delay_ms_abortable(SWEEP_STEP_MS)) {
			aborted = 1;
			break;
		}
		if (v >= hi)
			break;
		v = (hi - v < step) ? hi : v + step;
	}
	MREG(ch, M_CTRL) = 0;

	if (aborted)
		kprintf("  stopped at duty=%lu (motor off)\r\n", v);
	else
		kprintf("  reached duty=%lu (motor off)\r\n", v);
}

// ── 실물 엔코더 속도 PID ───────────────────────────────────────────────
//
// v <ch> <target> [seconds]
//
// target의 단위는 "10ms 동안의 엔코더 count"다. 이 모터는 출력축 1회전이
// 약 2000 count이므로, 100Hz 제어에서 target=30은 약 90 rpm에 해당한다.
// 목표를 count/tick으로 두면 PPR/감속비 환산 없이도 제어 자체는 가능하다.
//
// 안전을 위해 기본 5초, 최장 30초만 실행하고 출력은 period의 50%로 제한한다.
// UART 키 하나가 들어오면 즉시 정지한다. 안정화 전에는 낮은 target(예: 3)부터
// 시작하고, gain은 g 명령으로 한 번에 하나씩 조정한다.

#define SPEED_HZ             100UL
#define SPEED_TICK_CYC       (CPU_HZ / SPEED_HZ)
#define SPEED_DEFAULT_SECS   5UL
#define SPEED_MAX_SECS       30UL
#define SPEED_MAX_TARGET     100L
#define SPEED_MIN_DUTY       3000U
#define SPEED_MAX_DUTY       4000U

typedef struct {
	float integ;
	long prev_err;
} speed_pid_t;

// 커스텀 명령 기준의 샘플 단위 PID:
//   I[n] = I[n-1] + e[n], D[n] = e[n] - e[n-1]
//   u[n] = Kp*e[n] + Ki*I[n] + Kd*D[n]
// D항은 양자화된 속도에 민감하므로 기본값은 0으로 둔다.
static float speed_kp = 80.0f;
static float speed_ki = 4.0f;
static float speed_kd = 0.0f;

// signed PID 출력을 direction + non-negative duty 레지스터로 변환한다.
// 방향 전환 시에는 duty를 먼저 0으로 내려 L298N 입력이 순간적으로 반대가 되는 것을 피한다.
static void motor_set_signed_duty(unsigned ch, float out)
{
	unsigned dir = out < 0.0f;
	float mag = dir ? -out : out;
	uint32_t ctrl = CTRL_EN | (dir ? CTRL_DIR : 0);

	if (mag > (float)SPEED_MAX_DUTY)
		mag = (float)SPEED_MAX_DUTY;
	if (((MREG(ch, M_CTRL) ^ ctrl) & CTRL_DIR) != 0)
		MREG(ch, M_DUTY) = 0;
	MREG(ch, M_CTRL) = ctrl;
	MREG(ch, M_DUTY) = (uint32_t)mag;
}

static float speed_pid_step(speed_pid_t *state, long target, long measured)
{
	long err = target - measured;
	float integ = state->integ + (float)err;
	float out = speed_kp * (float)err + speed_ki * integ +
		speed_kd * (float)(err - state->prev_err);

	// 의도적으로 anti-windup/적분 제한은 넣지 않는다. VFPID 기준 식과 동일하게
	// 매 샘플 적분한다. 실제 모터 출력의 범위 제한은 motor_set_signed_duty()가 한다.
	state->integ = integ;
	state->prev_err = err;
	return out;
}

static void cmd_speed_pid(const char *p)
{
	unsigned ch;
	unsigned long secs = SPEED_DEFAULT_SECS;
	unsigned long tick, ticks, overruns = 0;
	long target, prev_pos, pos = 0, speed = 0;
	float out = 0.0f;
	speed_pid_t state = { 0.0f, 0 };
	int aborted = 0;

	if (!parse_ch(&p, &ch) || !parse_snum(&p, &target)) {
		kprintf("  ! usage: v <ch> <target-counts/10ms> [seconds]\r\n");
		return;
	}
	if (target < -SPEED_MAX_TARGET || target > SPEED_MAX_TARGET) {
		kprintf("  ! target must be in -%ld..%ld counts/10ms\r\n",
			SPEED_MAX_TARGET, SPEED_MAX_TARGET);
		return;
	}
	if (parse_num(&p, &secs)) {
		if (secs < 1 || secs > SPEED_MAX_SECS) {
			kprintf("  ! seconds must be 1..%lu\r\n", SPEED_MAX_SECS);
			return;
		}
	}

	// 현재 위치부터 delta를 재므로 시작 위치는 목표에 영향을 주지 않는다.
	prev_pos = (int32_t)MREG(ch, M_ENCPOS);
	MREG(ch, M_DUTY) = 0;
	MREG(ch, M_CTRL) = 0;
	ticks = secs * SPEED_HZ;

	kprintf("  speed PID ch%u: target=%ld counts/10ms, %lu s\r\n", ch, target, secs);
	kprintf("  gains: Kp=%d Ki=%d Kd=%d, duty limit=%u; press any key to stop\r\n",
		(int)speed_kp, (int)speed_ki, (int)speed_kd, SPEED_MAX_DUTY);
	drain_input();

	for (tick = 0; tick < ticks; tick++) {
		uint64_t start = rdmcycle();
		long delta;

		if (kgetc_nb() >= 0) {
			aborted = 1;
			break;
		}
		pos = (int32_t)MREG(ch, M_ENCPOS);
		// uint32_t 차를 다시 int32_t로 해석하면 position wrap도 올바르게 처리된다.
		delta = (long)(int32_t)((uint32_t)pos - (uint32_t)prev_pos);
		prev_pos = pos;
		speed = delta;
		out = speed_pid_step(&state, target, speed);
		if (target > 0)
			out += 3000.0f;   // 정방향 기본 duty
		else if (target < 0)
			out -= 3000.0f;   // 역방향 기본 duty
		else
			out = 0.0f;
		motor_set_signed_duty(ch, out);

		// UART 출력은 0.25초마다만 해서 제어 루프 간섭을 제한한다.
		if ((tick % 25UL) == 0)
			kprintf("    t=%lu.%02lu pos=%ld speed=%ld target=%ld duty=%ld\r\n",
				tick / SPEED_HZ, tick % SPEED_HZ, pos, speed, target, (long)out);

		if (rdmcycle() - start > SPEED_TICK_CYC)
			overruns++;
		else
			while (rdmcycle() - start < SPEED_TICK_CYC)
				;
	}

	MREG(ch, M_CTRL) = 0;
	kprintf("  PID %s: ticks=%lu overruns=%lu final pos=%ld speed=%ld\r\n",
		aborted ? "stopped" : "done", tick, overruns, pos, speed);
}

// x <ch> <delta-count> [seconds]
// 예: x 0 1000 10  -> ch0를 현재 위치에서 정방향 1000 count 이동
#define POS_KP             0.01f
#define POS_MAX_SPEED      10L
#define POS_ACCEL_PER_TICK 1L
#define POS_TOLERANCE      8L
#define POS_DEFAULT_SECS   10UL

static void cmd_position(const char *p)
{
    unsigned ch;
    unsigned long secs = POS_DEFAULT_SECS;
    unsigned long tick, ticks, overruns = 0;
    long delta, start_pos, goal_pos, prev_pos, pos = 0, speed = 0;
    long pos_err, want_speed = 0, speed_cmd = 0;
    float out = 0.0f;
    speed_pid_t state = { 0.0f, 0 };
    int aborted = 0;
    int reached = 0;

    if (!parse_ch(&p, &ch) || !parse_snum(&p, &delta)) {
        kprintf("  ! usage: x <ch> <delta-count> [seconds]\r\n");
        return;
    }
    if (parse_num(&p, &secs)) {
        if (secs < 1 || secs > SPEED_MAX_SECS) {
            kprintf("  ! seconds must be 1..%lu\r\n", SPEED_MAX_SECS);
            return;
        }
    }

    start_pos = (int32_t)MREG(ch, M_ENCPOS);
    goal_pos = (long)(int32_t)((uint32_t)start_pos + (uint32_t)delta);
    prev_pos = start_pos;
    ticks = secs * SPEED_HZ;

    kprintf("  position ch%u: start=%ld goal=%ld delta=%ld\r\n",
        ch, start_pos, goal_pos, delta);
    drain_input();

    for (tick = 0; tick < ticks; tick++) {
        uint64_t start = rdmcycle();

        if (kgetc_nb() >= 0) {
            aborted = 1;
            break;
        }

        pos = (int32_t)MREG(ch, M_ENCPOS);
        speed = (long)(int32_t)((uint32_t)pos - (uint32_t)prev_pos);
        prev_pos = pos;

        // 목표 위치까지 남은 거리
        pos_err = (long)(int32_t)((uint32_t)goal_pos - (uint32_t)pos);

        // 목표에 충분히 가까우면 끝
        if (pos_err >= -POS_TOLERANCE && pos_err <= POS_TOLERANCE) {
            reached = 1;
            break;
        }

        // 위치 오차 -> 목표 속도
        want_speed = (long)((float)pos_err * POS_KP);

        if (want_speed > POS_MAX_SPEED)
            want_speed = POS_MAX_SPEED;
        if (want_speed < -POS_MAX_SPEED)
            want_speed = -POS_MAX_SPEED;

        // 너무 가까워 캐스팅 결과가 0이 되어도 목표 방향으로 아주 천천히 이동
        if (want_speed == 0)
            want_speed = (pos_err > 0) ? 1 : -1;

        // 가속/감속 제한: 속도 목표가 한 번에 변하지 않게 한다
        if (speed_cmd < want_speed) {
            speed_cmd += POS_ACCEL_PER_TICK;
            if (speed_cmd > want_speed)
                speed_cmd = want_speed;
        } else if (speed_cmd > want_speed) {
            speed_cmd -= POS_ACCEL_PER_TICK;
            if (speed_cmd < want_speed)
                speed_cmd = want_speed;
        }

        // 기존의 단순 PID 코어를 속도 제어에 사용
        out = speed_pid_step(&state, speed_cmd, speed);

        // 개루프에서 확인한 기동 duty 3000을 기준으로 PID 보정값을 더한다.
        if (speed_cmd > 0)
            out += 3000.0f;
        else
            out -= 3000.0f;

        motor_set_signed_duty(ch, out);

        if ((tick % 25UL) == 0)
            kprintf("    pos=%ld goal=%ld err=%ld speed=%ld cmd=%ld duty=%ld\r\n",
                pos, goal_pos, pos_err, speed, speed_cmd, (long)out);

        if (rdmcycle() - start > SPEED_TICK_CYC)
            overruns++;
        else
            while (rdmcycle() - start < SPEED_TICK_CYC)
                ;
    }

    MREG(ch, M_CTRL) = 0;
    kprintf("  position %s: pos=%ld goal=%ld ticks=%lu overruns=%lu\r\n",
        reached ? "reached" : (aborted ? "stopped" : "timeout"),
        pos, goal_pos, tick, overruns);
}

static void cmd_speed_gains(const char *p)
{
	unsigned long kp, ki, kd;

	if (*skip_ws(p) == '\0') {
		kprintf("  gains: Kp=%d Ki=%d Kd=%d (v uses counts/10ms)\r\n",
			(int)speed_kp, (int)speed_ki, (int)speed_kd);
		return;
	}
	if (!parse_num(&p, &kp) || !parse_num(&p, &ki) || !parse_num(&p, &kd) ||
	    kp > 1000UL || ki > 1000UL || kd > 1000UL) {
		kprintf("  ! usage: g [Kp Ki Kd], each 0..1000\r\n");
		return;
	}
	speed_kp = (float)kp;
	speed_ki = (float)ki;
	speed_kd = (float)kd;
	kprintf("  gains set: Kp=%lu Ki=%lu Kd=%lu\r\n", kp, ki, kd);
}

static void handle(const char *p)
{
	unsigned long a, b;
	unsigned ch, c;
	const char *rgn = 0;
	int force = 0;
	char cmd;

	p = skip_ws(p);
	cmd = *p;
	if (cmd == '\0')
		return;
	p++;

	// 'r!' / 'w!' 는 매핑 검사를 건너뛴다. 위험한 쪽이 타이핑을 더 하게 둔다.
	if (*p == '!') {
		force = 1;
		p++;
	}

	switch (cmd) {
	case '?':
	case 'h':
		help();
		break;

	case 'i':
		show_status();
		break;

	case 'p':
		if (!parse_num(&p, &a)) {
			kprintf("  ! usage: p <val>\r\n");
			break;
		}
		if (a < 2) {
			kprintf("  ! period must be >= 2\r\n");
			break;
		}
		for (c = 0; c < MOTOR_NCH; c++)
			MREG(c, M_PERIOD) = (uint32_t)a;
		kprintf("  period=%lu  f_pwm=%lu Hz (all channels)\r\n",
			a, (unsigned long)CPU_HZ / a);
		break;

	case 'd':
		if (!parse_ch(&p, &ch))
			break;
		if (!parse_num(&p, &a)) {
			kprintf("  ! usage: d <ch> <val>\r\n");
			break;
		}
		MREG(ch, M_DUTY) = (uint32_t)a;
		kprintf("  ch%u duty=%lu\r\n", ch, a);
		break;

	case 'e':
		if (!parse_ch(&p, &ch))
			break;
		if (!parse_num(&p, &a)) {
			kprintf("  ! usage: e <ch> <dir 0|1>\r\n");
			break;
		}
		MREG(ch, M_CTRL) = CTRL_EN | (a ? CTRL_DIR : 0);
		kprintf("  ch%u RUN dir=%u duty=%u period=%u\r\n",
			ch, a ? 1u : 0u, MREG(ch, M_DUTY), MREG(ch, M_PERIOD));
		break;

	case 'o':
		if (*skip_ws(p) == '\0') {
			stop_all();
			kprintf("  ALL STOP\r\n");
		} else if (parse_ch(&p, &ch)) {
			MREG(ch, M_CTRL) = 0;
			kprintf("  ch%u STOP\r\n", ch);
		}
		break;

	case 's':
		cmd_sweep(p);
		break;

	case 'v':
		cmd_speed_pid(p);
		break;

	case 'g':
		cmd_speed_gains(p);
		break;

	case 'x':
		cmd_position(p);
		break;

	case 'm':
		print_mmio_map();
		break;

	case 'k':
		cmd_skew(p);
		break;

	case 'r':
		if (!parse_addr(&p, &a)) {
			kprintf("  ! usage: r <hex addr>\r\n");
			break;
		}
		if (!force && !(rgn = addr_region(a))) {
			kprintf("  ! 0x%lx is unmapped or misaligned -- refused.\r\n", a);
			kprintf("    reading it would hang the bus (recovery = reprogram).\r\n");
			kprintf("    use 'r! 0x%lx' to force.\r\n", a);
			print_mmio_map();
			break;
		}
		kprintf("  [0x%lx] = 0x%08x%s%s\r\n", a, *(volatile uint32_t *)a,
			rgn ? "  " : "", rgn ? rgn : "");
		break;

	case 'w':
		if (!parse_addr(&p, &a) || !parse_num(&p, &b)) {
			kprintf("  ! usage: w <hex addr> <val>\r\n");
			break;
		}
		if (!force && !(rgn = addr_region(a))) {
			kprintf("  ! 0x%lx is unmapped or misaligned -- refused.\r\n", a);
			kprintf("    use 'w! 0x%lx <val>' to force.\r\n", a);
			print_mmio_map();
			break;
		}
		*(volatile uint32_t *)a = (uint32_t)b;
		kprintf("  [0x%lx] <- 0x%lx%s%s\r\n", a, b,
			rgn ? "  " : "", rgn ? rgn : "");
		break;

	default:
		kprintf("  ! unknown command '%c' (? for help)\r\n", cmd);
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
		if (c == 0x7f || c == 0x08) {          // BS / DEL
			if (n > 0) {
				n--;
				kputs("\b \b");
			}
			continue;
		}
		if (c == 0x03) {                       // Ctrl-C
			n = 0;
			kputs("^C\r\n");
			break;
		}
		if (c < 0x20 || c > 0x7e)              // 그 외 제어문자는 버린다
			continue;
		if (n < max - 1) {
			buf[n++] = (char)c;
			kputc((char)c);
		}
	}
	buf[n] = '\0';
}

// ── main ────────────────────────────────────────────────────────────────

static char line[96];

int main(void)
{
	unsigned c;

	uart_init();

	// 부팅 직후 무조건 정지 상태에서 시작한다 (RegInit 도 0 이지만 명시적으로).
	stop_all();
	for (c = 0; c < MOTOR_NCH; c++)
		MREG(c, M_PERIOD) = DEFAULT_PERIOD;

	kprintf("\r\n=== motor baremetal monitor ===\r\n");
	kprintf("  motor@0x%lx  %d ch  stride 0x%lx\r\n",
		MOTOR_BASE, MOTOR_NCH, MOTOR_STRIDE);
	kprintf("  cpu %lu Hz, period %d -> f_pwm %lu Hz\r\n",
		(unsigned long)CPU_HZ, DEFAULT_PERIOD, (unsigned long)CPU_HZ / DEFAULT_PERIOD);
	kprintf("  all channels stopped. '?' for help.\r\n");

	for (;;) {
		kprintf("motor> ");
		readline(line, (int)sizeof(line));
		handle(line);
	}
}
