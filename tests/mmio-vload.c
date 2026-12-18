// MMIO 영역에 대한 벡터 로드가 몇 번의 버스 트랜잭션으로 나가는가?
//
// 배경 (report/26-08-16.md 9절):
//   엔코더 위치를 축마다 하나씩 읽으면 TileLink 왕복이 N번이다. 읽기는 posted 가
//   아니라 블로킹이라 그 지연이 통째로 드러난다. 위치 레지스터를 연속 배치하고
//   vle32.v 로 한 번에 긁어오면 왕복이 1번으로 줄어들 것 — 이라는 게 설계 가설이다.
//
//   그런데 그게 성립하는지는 명령어가 아니라 "메모리 시스템 구현"이 정한다.
//   캐시 가능 영역은 캐시라인 단위로 뭉치지만, 비캐시(MMIO) 영역은 원소 단위로
//   쪼개는 구현이 흔하다. 쪼개지면 packed 레이아웃을 만들어도 이득이 없고,
//   설계 방향을 DMA 쪽으로 틀어야 한다.
//
// 측정 방법:
//   파형 없이 사이클 수만으로 판별한다.
//     - 스칼라 lw N번: 매번 블로킹이므로 N × (왕복지연)
//     - vle32.v vl=N:  한 트랜잭션이면 1 × (왕복지연) 부근,
//                      N개로 쪼개지면 스칼라와 비슷하거나(직렬) 그 사이(파이프라인)
//   비교 기준으로 DRAM(캐시 가능)에 대한 같은 접근도 잰다.
//
// 대상: SaturnMotorRocketConfig (VLEN=512, DLEN=256, SBus 256bit)
//   sims/verilator/simulator-chipyard.harness-SaturnMotorRocketConfig ./mmio-vload.riscv

#include <stdio.h>
#include <stdint.h>

// 모터 peripheral. 채널 c 는 +c*0x20.
//   +0x00 CTRL  +0x04 DUTY  +0x08 PERIOD  +0x0C COUNT  +0x10 ENCPOS
// 0x4000 부터 연속 워드가 5개 있으므로 vl=4 까지는 확실히 정의된 영역이다.
#define MOTOR_BASE 0x4000UL
#define MREG(off)  (*(volatile uint32_t *)(MOTOR_BASE + (off)))

static inline uint64_t rdcycle_(void)
{
	uint64_t x;
	__asm__ __volatile__ ("csrr %0, cycle" : "=r" (x) :: "memory");
	return x;
}

// 결과가 최적화로 사라지지 않도록 흘려보낼 곳
static volatile uint32_t sink32;
static volatile uint64_t sink64;

// ── 스칼라: lw 를 N번. 각각이 블로킹 왕복이다 ──────────────────────────
#define SCALAR_LOADS(base)                                              \
	do {                                                            \
		uint32_t a = MREG((base) + 0x00);                       \
		uint32_t b = MREG((base) + 0x04);                       \
		uint32_t c = MREG((base) + 0x08);                       \
		uint32_t d = MREG((base) + 0x0C);                       \
		sink32 = a ^ b ^ c ^ d;                                 \
	} while (0)

// ── 벡터: vle32.v. 결과를 실제로 써야 죽은 코드로 안 잘린다 ────────────
static inline uint32_t vload4_use(unsigned long addr)
{
	uint32_t out;
	__asm__ __volatile__ (
		"vsetivli t0, 4, e32, m1, ta, ma\n\t"
		"vle32.v  v1, (%1)\n\t"
		"vmv.x.s  %0, v1\n\t"
		: "=r" (out)
		: "r" (addr)
		: "t0", "v1", "memory");
	return out;
}

// vl=8 (32바이트). DLEN=256 이므로 이게 "8축을 한 번에" 에 해당한다.
static inline uint32_t vload8_use(unsigned long addr)
{
	uint32_t out;
	__asm__ __volatile__ (
		"vsetivli t0, 8, e32, m1, ta, ma\n\t"
		"vle32.v  v1, (%1)\n\t"
		"vmv.x.s  %0, v1\n\t"
		: "=r" (out)
		: "r" (addr)
		: "t0", "v1", "memory");
	return out;
}

#define vload4(a) ((void)vload4_use(a))

#define REPS 32

int main(void)
{
	uint64_t t0, t1;
	uint64_t sc_mmio, vec_mmio, sc_dram, vec_dram;
	uint64_t sc1_mmio, vec8_mmio, vec8_dram;
	long vec_base, mmio_mem_vec, mmio_mem_vec8;
	int i;
	static uint32_t dram_buf[8] __attribute__((aligned(32)));

	printf("=== MMIO vector-load transaction probe ===\n");
	printf("target: motor peripheral @ 0x%lx, 4 consecutive 32-bit regs\n\n",
	       MOTOR_BASE);

	for (i = 0; i < 8; i++)
		dram_buf[i] = (uint32_t)(i * 7 + 1);

	// 워밍업 — 첫 접근의 I$ 미스와 벡터 유닛 기동을 측정에서 뺀다
	SCALAR_LOADS(0x00);
	vload4(MOTOR_BASE);
	sink32 = dram_buf[0];
	vload4((unsigned long)dram_buf);

	// ── ① MMIO 스칼라 4회 ──
	t0 = rdcycle_();
	for (i = 0; i < REPS; i++)
		SCALAR_LOADS(0x00);
	t1 = rdcycle_();
	sc_mmio = (t1 - t0) / REPS;

	// ── ② MMIO 벡터 1회 (4원소) ──
	t0 = rdcycle_();
	for (i = 0; i < REPS; i++)
		sink32 = vload4_use(MOTOR_BASE);
	t1 = rdcycle_();
	vec_mmio = (t1 - t0) / REPS;

	// ── ③ DRAM 스칼라 4회 (캐시 가능 — 비교 기준) ──
	t0 = rdcycle_();
	for (i = 0; i < REPS; i++) {
		uint32_t a = dram_buf[0], b = dram_buf[1];
		uint32_t c = dram_buf[2], d = dram_buf[3];
		sink32 = a ^ b ^ c ^ d;
	}
	t1 = rdcycle_();
	sc_dram = (t1 - t0) / REPS;

	// ── ④ DRAM 벡터 1회 ──
	t0 = rdcycle_();
	for (i = 0; i < REPS; i++)
		sink32 = vload4_use((unsigned long)dram_buf);
	t1 = rdcycle_();
	vec_dram = (t1 - t0) / REPS;

	// ── ⑤ MMIO 스칼라 1회 — 왕복 지연 그 자체 ──
	t0 = rdcycle_();
	for (i = 0; i < REPS; i++)
		sink32 = MREG(0x10);            // ENCPOS
	t1 = rdcycle_();
	sc1_mmio = (t1 - t0) / REPS;

	// ── ⑥ MMIO 벡터 vl=8 (32바이트 = 8축분) ──
	t0 = rdcycle_();
	for (i = 0; i < REPS; i++)
		sink32 = vload8_use(MOTOR_BASE);
	t1 = rdcycle_();
	vec8_mmio = (t1 - t0) / REPS;

	// ── ⑦ DRAM 벡터 vl=8 (벡터 오버헤드 기준선) ──
	t0 = rdcycle_();
	for (i = 0; i < REPS; i++)
		sink32 = vload8_use((unsigned long)dram_buf);
	t1 = rdcycle_();
	vec8_dram = (t1 - t0) / REPS;

	sink64 = sc_mmio + vec_mmio + sc_dram + vec_dram + sc1_mmio + vec8_mmio;

	printf("per-iteration cycles (avg of %d):\n", REPS);
	printf("  MMIO  scalar x1 : %lu   <- one blocking round trip\n",
	       (unsigned long)sc1_mmio);
	printf("  MMIO  scalar x4 : %lu\n", (unsigned long)sc_mmio);
	printf("  MMIO  vle32 vl=4: %lu\n", (unsigned long)vec_mmio);
	printf("  MMIO  vle32 vl=8: %lu\n", (unsigned long)vec8_mmio);
	printf("  DRAM  scalar x4 : %lu   <- cache hit, memory ~free\n",
	       (unsigned long)sc_dram);
	printf("  DRAM  vle32 vl=4: %lu   <- vector instruction overhead baseline\n",
	       (unsigned long)vec_dram);
	printf("  DRAM  vle32 vl=8: %lu\n", (unsigned long)vec8_dram);

	// 벡터 명령 자체의 고정 비용을 빼야 메모리 비용이 보인다.
	// DRAM 은 캐시 히트라 메모리 시간이 거의 0 이므로 그 값이 곧 기준선이다.
	vec_base      = (long)vec_dram;
	mmio_mem_vec  = (long)vec_mmio  - vec_base;
	mmio_mem_vec8 = (long)vec8_mmio - (long)vec8_dram;

	printf("\nmemory cost with vector overhead removed:\n");
	printf("  4 scalar MMIO reads : ~%ld cyc  (%lu each)\n",
	       (long)sc_mmio, (unsigned long)sc1_mmio);
	printf("  vle32 vl=4 on MMIO  : ~%ld cyc\n", mmio_mem_vec);
	printf("  vle32 vl=8 on MMIO  : ~%ld cyc\n", mmio_mem_vec8);

	printf("\ninterpretation:\n");
	if (mmio_mem_vec < (long)sc1_mmio * 2)
		printf("  vector memory cost is below 2 round trips while 4 scalar reads\n"
		       "  cost ~%ld. The elements are NOT four independent blocking trips.\n"
		       "  -> packed ENCPOS layout + vle32 should pay off.\n",
		       (long)sc_mmio);
	else if (mmio_mem_vec < (long)sc_mmio)
		printf("  vector is cheaper than 4 scalar reads but well above one trip.\n"
		       "  -> split into per-element accesses that pipeline.\n"
		       "     packed layout helps partially; DMA is the larger win.\n");
	else
		printf("  no benefit: split into separate serial MMIO accesses.\n"
		       "  -> packed ENCPOS layout will NOT help; go the DMA route.\n");

	printf("\nnote: cycle counts bound the answer but do not prove transaction\n"
	       "      count. confirm on a waveform (debug simulator) before committing\n"
	       "      RTL changes.\n");
	return 0;
}
