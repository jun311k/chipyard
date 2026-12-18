// 호스트에서 도는 모니터 테스트.
//
// SD 를 굽고 부팅하는 사이클이 회당 ~2.5분이라, 파서/포맷터 버그를 실물에서 찾으면
// 손해가 크다. MMIO 를 가짜 배열로 돌려놓고 명령 처리 전체를 여기서 검사한다.
//
//   make -C test && test/build/test_monitor
//
// 검사 대상:
//   1. kprintf  — 진짜 uart.c 를 그대로 컴파일해 glibc snprintf 와 대조
//   2. parse_num — 10진/16진/경계
//   3. 명령 처리 — 가짜 레지스터에 실제로 뭐가 쓰이는지

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <inttypes.h>

// ── 가짜 하드웨어 ──────────────────────────────────────────────────────
// 2채널 × 0x20 바이트. MOTOR_BASE 를 이 배열로 덮어써서 monitor.c 를 끌어온다.
static uint8_t fake_motor[0x40] __attribute__((aligned(8)));

// ── 출력 캡처 (fake_uart.h 가 선언, 여기서 구현) ────────────────────────
static char out[8192];
static size_t outn;

// 토글 루프가 도는 "도중"의 CTRL 값을 훔쳐본다.
//
// 명령이 끝날 때 안전을 위해 CTRL 을 0 으로 되돌리므로, 끝난 뒤에 검사하면
// enable 을 켰었는지 알 수 없다. 토글 루프는 heartbeat 로 kputc 를 부르므로
// 그 순간을 붙잡는다. |= 로 누적하니 한 번이라도 켜졌으면 남는다.
static uint32_t ctrl_seen0, ctrl_seen1;

void kputc(char c)
{
	ctrl_seen0 |= *(volatile uint32_t *)(fake_motor + 0x00);
	ctrl_seen1 |= *(volatile uint32_t *)(fake_motor + 0x20);

	if (outn + 1 < sizeof(out))
		out[outn++] = c;
	out[outn] = '\0';
}

// 기본은 "키 없음"(-1) 이라 스윕이 중단 없이 끝까지 간다.
// key_after > 0 으로 두면 그 횟수만큼 호출된 뒤 키가 눌린 것처럼 동작한다 —
// k 명령처럼 사용자가 멈춰야 끝나는 루프를 테스트하기 위한 장치.
static int key_after = 0;
static int key_calls = 0;

// RX FIFO 에 미리 들어 있는 잔여 문자 수. 명령 Enter 의 LF 가 남는 상황을 흉내낸다.
static int pending_chars;

// kgetc_nb 총 호출 횟수.
static int kgetc_calls;

int kgetc_nb(void)
{
	kgetc_calls++;

	if (pending_chars > 0) {        // 잔여 문자부터 흘려보낸다
		pending_chars--;
		return '\n';
	}
	if (key_after > 0 && ++key_calls >= key_after)
		return ' ';
	return -1;
}

static void arm_key(int after)
{
	key_after = after;
	key_calls = 0;
}

// "sink=<n>" 에서 n 을 뽑는다.
// sink 는 PID 계산 결과를 흘려보내는 값이라, 이게 0 이면 컴파일러가
// PID 루프를 통째로 최적화해 없앴다는 뜻이다 (= 측정이 무의미해진다).
static long parse_sink(const char *s)
{
	const char *p = strstr(s, "sink=");
	long v = 0;
	int neg = 0;

	if (!p)
		return 0;
	p += 5;
	if (*p == '-') { neg = 1; p++; }
	while (*p >= '0' && *p <= '9')
		v = v * 10 + (*p++ - '0');
	return neg ? -v : v;
}

static void reset_out(void)
{
	outn = 0;
	out[0] = '\0';
}

// ── 검사 대상 본체 ─────────────────────────────────────────────────────
#define main monitor_main
#include "../monitor.c"
#undef main

// ── 검사 도구 ──────────────────────────────────────────────────────────
static int fails;
static int checks;

static void chk_str(const char *what, const char *got, const char *want)
{
	checks++;
	if (strcmp(got, want) != 0) {
		fails++;
		printf("FAIL  %s\n        got  \"%s\"\n        want \"%s\"\n", what, got, want);
	}
}

static void chk_u32(const char *what, uint32_t got, uint32_t want)
{
	checks++;
	if (got != want) {
		fails++;
		printf("FAIL  %s  got %u  want %u\n", what, got, want);
	}
}

static int contains(const char *hay, const char *needle)
{
	return strstr(hay, needle) != NULL;
}

static void chk_has(const char *what, const char *hay, const char *needle)
{
	checks++;
	if (!contains(hay, needle)) {
		fails++;
		printf("FAIL  %s\n        output lacks \"%s\"\n        output: %s\n", what, needle, hay);
	}
}

// addr_region() 을 직접 부른다. 명령(r/w)을 통한 검사는 "매핑된 주소" 경로를
// 확인할 수 없다 — 호스트에서 0x4000 을 역참조하면 segfault 나기 때문이다.
// 그래서 허용 경로는 여기서, 거부 경로는 명령 레벨에서 각각 검사한다.
static void chk_region(const char *what, unsigned long addr, const char *want)
{
	const char *got = addr_region(addr);

	checks++;
	if ((want == NULL) != (got == NULL) || (want && strcmp(got, want) != 0)) {
		fails++;
		printf("FAIL  %s\n        addr 0x%lx got %s want %s\n",
		       what, addr, got ? got : "(null)", want ? want : "(null)");
	}
}

static void chk_not(const char *what, const char *hay, const char *needle)
{
	checks++;
	if (contains(hay, needle)) {
		fails++;
		printf("FAIL  %s\n        output should NOT contain \"%s\"\n        output: %s\n", what, needle, hay);
	}
}

// kprintf 출력이 glibc snprintf 와 같은지. 우리가 지원하는 형식에 한해 동일해야 한다.
#define SAME(fmt, ...) do {                                             \
	char want[128];                                                 \
	snprintf(want, sizeof(want), fmt, __VA_ARGS__);                 \
	reset_out();                                                    \
	kprintf(fmt, __VA_ARGS__);                                      \
	chk_str("kprintf(\"" fmt "\")", out, want);                     \
} while (0)

static void test_kprintf(void)
{
	SAME("%d", 42);
	SAME("%d", -42);
	SAME("%d", 0);
	SAME("%u", 4294967295u);
	SAME("%lu", 18446744073709551615UL);
	SAME("%ld", (long)INT64_MIN);          // 부호 뒤집기 경계
	SAME("%x", 0xdeadbeefu);
	SAME("%lx", 0x123456789abcdefUL);
	SAME("%s", "hello");
	SAME("%c", 'z');

	// 폭 지정 — 상태 테이블 정렬이 여기에 걸려 있다
	SAME("%6u", 7u);
	SAME("%8u", 5000u);
	SAME("%04x", 0xffu);
	SAME("0x%08x", 0x4000u);
	SAME("%8d", -1234);                    // 공백 패딩 + 음수: 부호가 패딩 안쪽
	SAME("%08d", -1234);                   // 0 패딩 + 음수: 부호가 패딩 바깥쪽
	SAME("%4d", -5);
	SAME("%3lu", 100UL);
	SAME("%2u", 12345u);                   // 폭보다 긴 값은 안 잘린다

	// 리터럴 %
	reset_out();
	kprintf("a%%b");
	chk_str("kprintf(\"a%%b\")", out, "a%b");

	// 실제로 모니터가 쓰는 조합
	SAME("  %2u  %2u %3u %8u %8u %8u %8d\r\n", 1u, 1u, 0u, 2500u, 5000u, 123u, -7);
}

static void test_parse_num(void)
{
	struct { const char *in; int ok; unsigned long val; } cases[] = {
		{ "0",        1, 0 },
		{ "5000",     1, 5000 },
		{ "  42",     1, 42 },          // 앞 공백 허용
		{ "0x4000",   1, 0x4000 },
		{ "0X10",     1, 0x10 },
		{ "0xdeadBEEF", 1, 0xdeadbeefUL },
		{ "",         0, 0 },
		{ "abc",      0, 0 },           // 10진 문맥에서 a 는 숫자가 아니다
		{ "12abc",    1, 12 },          // 숫자까지만 먹고 멈춘다
	};
	size_t i;

	for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		const char *p = cases[i].in;
		unsigned long v = 0xdeadUL;
		int ok = parse_num(&p, &v);

		checks++;
		if (ok != cases[i].ok || (ok && v != cases[i].val)) {
			fails++;
			printf("FAIL  parse_num(\"%s\")  ok=%d val=%lu  want ok=%d val=%lu\n",
			       cases[i].in, ok, v, cases[i].ok, cases[i].val);
		}
	}
}

// ── 명령 처리 ──────────────────────────────────────────────────────────
#define CH0_CTRL   (*(volatile uint32_t *)(fake_motor + 0x00))
#define CH0_DUTY   (*(volatile uint32_t *)(fake_motor + 0x04))
#define CH0_PERIOD (*(volatile uint32_t *)(fake_motor + 0x08))
#define CH0_ENCPOS (*(volatile uint32_t *)(fake_motor + 0x10))
#define CH1_CTRL   (*(volatile uint32_t *)(fake_motor + 0x20))
#define CH1_DUTY   (*(volatile uint32_t *)(fake_motor + 0x24))
#define CH1_PERIOD (*(volatile uint32_t *)(fake_motor + 0x28))
#define CH1_ENCPOS (*(volatile uint32_t *)(fake_motor + 0x30))

static void run(const char *cmd)
{
	reset_out();
	handle(cmd);
}

static void test_commands(void)
{
	// VFPID 기준 식: I += e, D = e - e_prev, u = Kp*e + Ki*I + Kd*D.
	// 포화/anti-windup 없이 매 샘플 적분하는지 직접 확인한다.
	{
		speed_pid_t state = { 0.0f, 0 };
		float out1, out2;

		speed_kp = 2.0f;
		speed_ki = 0.5f;
		speed_kd = 0.25f;
		out1 = speed_pid_step(&state, 10, 7);  // e=3, I=3, D=3 -> 8.25
		out2 = speed_pid_step(&state, 10, 8);  // e=2, I=5, D=-1 -> 6.25
		checks++;
		if (out1 < 8.24f || out1 > 8.26f || out2 < 6.24f || out2 > 6.26f ||
		    state.integ < 4.99f || state.integ > 5.01f || state.prev_err != 2) {
			fails++;
			printf("FAIL  speed_pid_step: simple PID recurrence mismatch\n");
		}
		speed_kp = 80.0f;
		speed_ki = 4.0f;
		speed_kd = 0.0f;
	}

	memset(fake_motor, 0, sizeof(fake_motor));

	// p — 전 채널 PERIOD
	run("p 3750");
	chk_u32("p: ch0 period", CH0_PERIOD, 3750);
	chk_u32("p: ch1 period", CH1_PERIOD, 3750);
	chk_has("p: f_pwm 계산", out, "f_pwm=20000 Hz");     // 75MHz / 3750

	// d — 채널별 DUTY
	run("d 0 1234");
	chk_u32("d: ch0 duty", CH0_DUTY, 1234);
	chk_u32("d: ch1 은 안 건드림", CH1_DUTY, 0);

	run("d 1 4321");
	chk_u32("d: ch1 duty", CH1_DUTY, 4321);

	// e — 구동. dir 0 = 정회전, 1 = 역회전
	run("e 0 0");
	chk_u32("e 0 0: enable only", CH0_CTRL, 1);
	run("e 0 1");
	chk_u32("e 0 1: enable|dir", CH0_CTRL, 3);
	run("e 1 1");
	chk_u32("e 1 1: ch1", CH1_CTRL, 3);

	// o <ch> — 해당 채널만 정지
	run("o 0");
	chk_u32("o 0: ch0 정지", CH0_CTRL, 0);
	chk_u32("o 0: ch1 유지", CH1_CTRL, 3);

	// o — 전 채널 정지
	run("e 0 0");
	run("o");
	chk_u32("o: ch0 정지", CH0_CTRL, 0);
	chk_u32("o: ch1 정지", CH1_CTRL, 0);
	chk_has("o: 전체정지 표시", out, "ALL STOP");

	// 채널 범위 검사 — 범위를 벗어난 채널이 다른 메모리를 밟으면 안 된다
	CH0_CTRL = 0;
	CH1_CTRL = 0;
	run("e 2 1");
	chk_has("범위 밖 채널 거부", out, "out of range");
	chk_u32("범위 밖: ch0 무변화", CH0_CTRL, 0);
	chk_u32("범위 밖: ch1 무변화", CH1_CTRL, 0);

	// 인자 누락
	run("d 0");
	chk_has("인자 누락 시 usage", out, "usage");
	run("p");
	chk_has("p 인자 누락", out, "usage");

	// period 하한 (0 이면 PWM 카운터가 wrap 을 못 해 duty 의미가 깨진다)
	CH0_PERIOD = 3750;
	run("p 0");
	chk_has("period 0 거부", out, "must be >= 2");
	chk_u32("period 0 이면 무변화", CH0_PERIOD, 3750);

	// 알 수 없는 명령
	run("q");
	chk_has("알 수 없는 명령", out, "unknown");

	// 빈 줄은 아무 일도 없어야 한다
	run("");
	chk_str("빈 줄", out, "");
	run("   ");
	chk_str("공백만", out, "");

	// r / w — 가짜 레지스터를 직접 찌른다.
	// 호스트 주소는 mmio_map 에 없으므로 강제 형식(r!/w!)을 써야 통과한다.
	CH1_DUTY = 0;
	{
		char cmd[64];
		snprintf(cmd, sizeof(cmd), "w! 0x%" PRIxPTR " 0x1f4", (uintptr_t)(fake_motor + 0x24));
		run(cmd);
		chk_u32("w!: 임의 주소 쓰기", CH1_DUTY, 500);

		snprintf(cmd, sizeof(cmd), "r! 0x%" PRIxPTR, (uintptr_t)(fake_motor + 0x24));
		run(cmd);
		chk_has("r!: 임의 주소 읽기", out, "0x000001f4");
	}

	// --- 2026-08-12 브링업에서 'r 4008' 로 보드를 멈춰먹고 추가한 가드 ---
	//
	// 주의: 매핑된 주소(0x4000 등)를 호스트에서 r 하면 진짜 그 주소를 역참조해서
	// segfault 난다. 그래서 여기서는 "거부되는 경로"와 "파싱 결과"만 검사한다.

	// addr_region 자체의 경계. 여기가 틀리면 멀쩡한 주소를 막거나
	// 위험한 주소를 통과시킨다 — 후자는 보드 정지로 이어진다.
	chk_region("region: motor 시작",     0x00004000UL, "motor");
	chk_region("region: motor 마지막",   0x00004ffcUL, "motor");
	chk_region("region: motor 바로 뒤",  0x00005000UL, NULL);
	chk_region("region: motor 바로 앞",  0x00003ffcUL, "errdev");
	chk_region("region: uart",           0x64000000UL, "uart");
	chk_region("region: spi",            0x64001000UL, "spi");
	chk_region("region: spi 마지막",     0x64001ffcUL, "spi");
	chk_region("region: spi 바로 뒤",    0x64002000UL, NULL);
	chk_region("region: dram 시작",      0x80000000UL, "dram");
	chk_region("region: dram 마지막",    0xfffffffcUL, "dram");
	chk_region("region: dram 바로 뒤",   0x100000000UL, NULL);
	chk_region("region: 빈 구간",        0x50000000UL, NULL);
	chk_region("region: 미정렬 +1",      0x00004001UL, NULL);
	chk_region("region: 미정렬 +2",      0x00004002UL, NULL);

	// 매핑 밖 주소는 역참조 전에 거부해야 한다
	run("r 50000000");
	chk_has("r: 매핑 밖 주소 거부", out, "refused");
	chk_has("r: 거부 시 맵 출력", out, "mapped regions:");

	// 주소는 16진수가 기본. 10진수로 읽혔다면 0x2faf080 이 찍힌다.
	chk_has("r: 주소는 16진수 기본", out, "0x50000000");
	chk_not("r: 10진수로 읽지 않는다", out, "0x2faf080");

	// "0x" 접두사를 붙여도 같은 주소여야 한다
	run("r 0x50000000");
	chk_has("r: 0x 접두사 붙여도 동일", out, "0x50000000");

	// 정렬 안 된 주소도 거부 (32비트 접근)
	run("r 4002");
	chk_has("r: 미정렬 주소 거부", out, "refused");

	// w 도 같은 가드를 지나야 한다
	run("w 50000000 1");
	chk_has("w: 매핑 밖 주소 거부", out, "refused");

	// --- k: skew 측정 ---
	//
	// 이 명령이 지켜야 할 계약 세 가지. 셋 다 실물에서 한 번씩 깨져봤다.
	//
	// ① enable(CTRL bit0)을 반드시 켠다.
	//    RTL 이 ena = enable & (count < duty) 라, enable 이 0 이면 duty 를 아무리
	//    흔들어도 핀이 LOW 에 머문다 → 로직 애널라이저에 아무것도 안 나온다.
	//
	// ② 토글은 중단 불가여야 한다.
	//    중단 가능하던 시절, 잔여 입력 하나로 루프가 조용히 끝났고 그러면 CTRL=0 이
	//    되어 핀이 LOW 로 고정됐다. 이건 "핀이 처음부터 안 움직인다"와 구별이 안 돼
	//    반나절을 태웠다. 이제는 입력이 쏟아져도 정해진 횟수를 다 돈다.
	//
	// ③ 끝나면 반드시 모터를 끈다.
	CH0_CTRL = 0; CH1_CTRL = 0; CH0_PERIOD = 0;
	ctrl_seen0 = ctrl_seen1 = 0;
	pending_chars = 5000;           // 입력이 끝없이 들어오는 상황
	arm_key(1);                     // 게다가 "키 눌림"도 항상 참
	run("k 4");
	arm_key(0);
	pending_chars = 0;

	chk_has("k: 중단 불가 명시", out, "cannot be interrupted");
	chk_has("k: 전량 완주", out, "done: 3750 cycles toggled.");
	chk_u32("k: 토글 중 ch0 enable ON", ctrl_seen0 & 1u, 1);
	chk_u32("k: 토글 중 ch1 enable ON", ctrl_seen1 & 1u, 1);
	chk_u32("k: period 설정", CH0_PERIOD, 5000);
	chk_u32("k: 끝나면 ch0 정지", CH0_CTRL, 0);
	chk_u32("k: 끝나면 ch1 정지", CH1_CTRL, 0);

	// --- k 의 세 모드 ---
	//
	// 목적은 "제어 루프 비용의 몇 %가 연산이고 몇 %가 버스인가" 를 분리하는 것.
	// 호스트에서는 사이클 수를 검증할 수 없다 (가짜 rdmcycle 이 실제 작업량을
	// 반영하지 않는다) — 그건 실물 보드에서 확인할 항목이다.
	// 여기서는 모드가 실제로 갈라지는지, 그리고 각 모드가 MMIO 를 진짜로
	// 건드리는지를 본다.
	run("k r 4");
	chk_has("k r: 모드 표시", out, "mode=read+calc");
	chk_has("k r: 축 수", out, "axes=4");
	chk_has("k r: 파형 단계 진행", out, "done: 3750 cycles toggled.");

	// 모드 w 는 안쪽에서 duty 를 쓰므로 파형이 무의미하다 → 건너뛰어야 한다
	run("k w 4");
	chk_has("k w: 모드 표시", out, "mode=read+calc+write");
	chk_has("k w: 파형 단계 생략", out, "scope phase skipped");
	chk_not("k w: 토글 안 함", out, "done: 3750 cycles toggled.");
	chk_u32("k w: 끝나면 ch0 정지", CH0_CTRL, 0);

	// 각 모드가 실제로 MMIO 를 건드리는지는 함수를 직접 불러 확인한다.
	// 명령 레벨로는 안 된다 — cmd_skew 의 측정 루프가 매 라운드 끝에 duty 를
	// 0 으로 되돌리므로, 명령이 끝난 뒤에는 쓰기 흔적이 지워져 있다.

	// B) 읽기: ENCPOS 값이 cp 로 들어와야 한다 (cp = pos * TICK_TO_DEG)
	CH0_ENCPOS = 500; CH1_ENCPOS = 500;
	skew_axes_init();
	pid_work_rd(4);
	checks++;
	if (skew_axes[0].cp < 4.0f || skew_axes[0].cp > 6.0f) {
		fails++;
		printf("FAIL  pid_work_rd: ENCPOS 를 안 읽음\n"
		       "        cp=%f (500 * 0.01 = 5.0 부근이어야 함)\n",
		       (double)skew_axes[0].cp);
	}

	// A) 연산만: ENCPOS 를 바꿔도 cp 가 그 값을 따라가면 안 된다
	CH0_ENCPOS = 9999; CH1_ENCPOS = 9999;
	skew_axes_init();
	pid_work(4);
	checks++;
	if (skew_axes[0].cp > 50.0f) {
		fails++;
		printf("FAIL  pid_work: 읽으면 안 되는데 ENCPOS 를 읽음  cp=%f\n",
		       (double)skew_axes[0].cp);
	}

	// C) 읽기+연산+쓰기: duty 가 실제로 갱신돼야 한다.
	//    ENCPOS=0 이면 오차 = setpoint(100) 라 출력이 양수로 커진다.
	CH0_ENCPOS = 0; CH1_ENCPOS = 0;
	CH0_DUTY = 0; CH1_DUTY = 0;
	skew_axes_init();
	pid_work_rdwr(4);
	checks++;
	if (CH0_DUTY == 0 || CH1_DUTY == 0) {
		fails++;
		printf("FAIL  pid_work_rdwr: duty 를 되쓰지 않음  ch0=%u ch1=%u\n",
		       CH0_DUTY, CH1_DUTY);
	}
	chk_u32("pid_work_rdwr: duty 가 period 로 포화", CH0_DUTY <= 5000, 1);

	run("k 0");
	chk_has("k: 축 수 표시", out, "axes=0");
	chk_has("k: 기본 모드 표시", out, "mode=calc");
	chk_has("k: 사이클 출력", out, "skew=");
	chk_has("k: ns 환산", out, "ns");
	chk_has("k: 스코프 안내", out, "probe IN1(ch0)=J53.1");
	chk_has("k: heartbeat", out, "...............");

	// PID 연산이 실제로 수행되는지.
	//
	// 이게 이 테스트에서 제일 중요하다. -O2 에서 컴파일러가 "결과를 아무도
	// 안 쓰네" 하고 pid_work 루프를 통째로 지워버리면, skew 측정은 그냥
	// 빈 루프를 재는 게 되어 완전히 무의미해진다. sink 로 결과를 흘려보내
	// 그 최적화를 막았고, 여기서 그게 유효한지 확인한다.
	//
	// (반면 "축이 늘면 skew 가 커진다" 는 호스트에서 검사할 수 없다.
	//  호스트용 가짜 rdmcycle 이 호출당 고정값을 더하므로 실제 작업량을
	//  반영하지 못한다 → 그건 실물 보드에서 확인할 항목이다.)
	{
		long sink_none, sink_many;

		arm_key(3);
		run("k 0");
		sink_none = parse_sink(out);

		arm_key(3);
		run("k 64");
		sink_many = parse_sink(out);

		chk_has("k: 축 수 반영", out, "axes=64");

		checks++;
		if (sink_none != 0) {
			fails++;
			printf("FAIL  k: n=0 이면 PID 를 돌리지 않아야 함\n        sink=%ld\n",
			       sink_none);
		}
		checks++;
		if (sink_many == 0) {
			fails++;
			printf("FAIL  k: PID 루프가 최적화로 사라짐 (sink=0)\n");
		}
	}
	arm_key(0);

	// m — 맵 출력. %-9s 왼쪽 정렬이 깨지면 여기서 잡힌다
	run("m");
	chk_has("m: motor 영역", out, "motor     0x00004000 .. 0x00004fff");
	chk_has("m: spi 영역",   out, "spi       0x64001000 .. 0x64001fff");
	chk_has("m: dram 영역",  out, "dram      0x80000000 .. 0xffffffff");

	// i — 상태 테이블. 정렬이 깨지면 여기서 잡힌다
	CH0_CTRL = 1; CH0_DUTY = 2500; CH0_PERIOD = 5000;
	CH1_CTRL = 3; CH1_DUTY = 4000; CH1_PERIOD = 5000;
	run("i");
	chk_has("i: 헤더", out, "ch  en dir     duty   period   pwmcnt   encpos");
	chk_has("i: ch0 행", out, "   0   1   0     2500     5000");
	chk_has("i: ch1 행", out, "   1   1   1     4000     5000");

	// s — 스윕. kgetc_nb 가 항상 -1 이라 중단 없이 끝까지 가고, 끝나면 반드시 정지해야 한다
	CH0_CTRL = 0; CH0_DUTY = 0; CH0_PERIOD = 5000;
	run("s 0 1000 2000 500");
	chk_has("s: 시작 duty", out, "duty=  1000");
	chk_has("s: 중간 duty", out, "duty=  1500");
	chk_has("s: 끝 duty", out, "duty=  2000");
	chk_u32("s: 끝나면 모터 정지", CH0_CTRL, 0);
	chk_u32("s: 마지막 duty 유지", CH0_DUTY, 2000);

	// step 이 hi 를 넘어가도 hi 에서 정확히 멈춰야 한다 (무한루프/오버슛 방지)
	run("s 0 1000 2200 500");
	chk_has("s: hi 에 정확히 착지", out, "duty=  2200");
	chk_u32("s: hi 초과 안 함", CH0_DUTY, 2200);

	// step 0 이면 1 로 보정 — 무한루프 방지
	run("s 0 100 102 0");
	chk_has("s: step 0 보정", out, "duty=   102");

	// hi < lo 는 거부
	run("s 0 2000 1000 100");
	chk_has("s: hi < lo 거부", out, "need hi >= lo");
}

int main(void)
{
	// 버퍼링 끄기. 이 테스트는 잘못된 주소를 역참조하면 segfault 로 죽을 수
	// 있는데, 버퍼에 남은 FAIL 메시지가 같이 날아가면 원인을 못 본다.
	setvbuf(stdout, NULL, _IONBF, 0);

	test_kprintf();
	test_parse_num();
	test_commands();

	printf("\n%d checks, %d failures\n", checks, fails);
	if (fails == 0)
		printf("MONITOR TEST: PASS\n");
	else
		printf("MONITOR TEST: FAIL\n");
	return fails != 0;
}
