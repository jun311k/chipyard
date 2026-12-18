# 핸드오프 — RVV/VFPID FPGA 실측 완료, MotorControl v2 설계 착수 직전

> 다른 채팅방에 붙여넣어 이어가기 위한 컨텍스트. 상세 기록은
> [26-08-19.md](26-08-19.md) (직전 회차), [26-08-16.md](26-08-16.md) (skew 측정).

너는 Chipyard/RISC-V SoC + Saturn VPU + FPGA + 베어메탈 제어를 아는 어시스턴트야.
아래가 현재 상태다. 이걸 전제로 이어서 진행한다.

## 현재 하드웨어/펌웨어 (둘 다 완성, 보드에서 동작 확인됨)

- **비트스트림**: `RocketMotorSaturnVCU118Config` — Rocket + Saturn(VLEN 512/DLEN 256/
  SBus 256) + VFPID 커스텀 유닛 + MotorControl 2ch, **50 MHz** (WNS +0.308).
  `fpga/generated-src/chipyard.fpga.vcu118.VCU118FPGATestHarness.RocketMotorSaturnVCU118Config/obj/VCU118FPGATestHarness.bit`
  프로그램: `vivado -mode batch -source fpga/program_motor.tcl -tclargs RocketMotorSaturnVCU118Config`
- **펌웨어**: `software/motor-baremetal/vec.c`
  빌드 `make MAIN=vec CPU_HZ=50000000`, 굽기 `sudo bash burn.sh build/vec.bin` (SD 섹터34)
  명령: `c/v/f [n]` 제어루프(work+wgap), `k <c|r|s|f|g|x> [n]` 커널벤치,
  `l <m> [n]` LA 스트로브, `r [n]` MMIO 읽기벤치
- 측정 규칙: **사이클로 비교** (50 MHz — 예전 75 MHz ns 와 혼용 금지),
  모든 값 **f64**, LA 는 **하강 엣지만** (상승은 프로브 오차 ±4.5 µs)

## 확정된 실측 (32축, 50 MHz)

| 항목 | 값 |
|---|---|
| 커널: scalar / strided / SoA / VFPID | 915 / 1252 / (LA≈417) / **254 cyc** — LA 로 18.0/25.25/8.33/4.54 µs 교차확인 |
| VFPID vs scalar 커널 | **3.6×** (축당 7 cyc) |
| VFPID vs strided = U280 4.6× 재현 | **4.93×** = 레이아웃 ≈3.0× × 융합 ≈1.6~1.8× |
| 제어 루프 (읽32+연산+쓰2) | 1554 / 1377 / 1352 — **전체 1.15×** (MMIO ~87% 지배) |
| 쓰기 n회 대칭화 후 쓰기 단계 폭 | RVV **8 µs** vs VFPID **18 µs** ← AoS out 회수 미스 32 vs 4라인 |
| AoS 청구서 3장 | 커널 명령 64vs40 / 읽기 흩뿌림 / 출력 회수 560 cyc |

핵심 결론: **연산은 이겼고 병목은 데이터 입출구.** 측정이 v2 명세를 역산함.

## 다음 작업 (우선순위순)

**A. 남은 측정** (보드+vec.bin 그대로):
1. `k r 32` (SoA mcycle, ≈417 예상 — 융합 몫 확정), `r 32` (읽기 바닥 ~1000 예상)
2. `k g 32` / `k x` — vfpid8/32. **미검증 RTL 경로** (인코딩 0x0E155457/0x0E055FD7,
   시퀀서가 vs2~vd 구간 처리라 동작해야 함. 굳으면 리셋). x 목표: 바닥 128 cyc 접근 여부
3. 대칭판 `c/v/f 32` work 기록 (f−v≈+500 예측), n 스윕(2..32)으로 f−v ∝ n 확인

**B. MotorControl v2** (설계 확정안 — 26-08-19.md §7):
- regmap: 기존 채널 유지 + `0x4400 SNAP`(전채널 1클럭 래치) + `0x4404 COMMIT`
  (bit0 즉시/bit1 PWM 경계) + `0x4480 ENCPOS_PK[32]` + `0x4500 DUTY_PK[32]` (128B 정렬, shadow)
- 사다리: ① vse32→MMIO 융합 시뮬 (tests/mmio-vload.c 의 스토어판) → ② Chisel+시뮬
  → ③ 재합성+vec.c v2 (여기까지 한 bake, skew 18µs→0 실측) → ④ Saturn 밀집 출력
- 결정 대기: **D1** 밀집 출력 = v0~v1 고정(추천) vs vd 지정 /
  **D2** 포화 = SW 벡터 4명령(추천) vs 유닛 내장 / **D3** MotorControl 먼저(추천)

**C. 그 뒤**: Saturn 밀집 출력 writeback (S7 → 밀집 element, AoS 청구서 3 제거),
리눅스 지터 실험 (RocketMotorVCU118Config + motor-linux, COMMIT 래치의 지터 면역 실증)

## 주의 (반복 함정)

- MMIO 미매핑 주소 접근 = CPU 행 (TileLink 무응답). vec.c 는 0x4000 존재 전제
- burn.sh 가드 유지 (루트디스크 거부/섹터34/yes/사후 cmp) — 절대 우회 금지
- 중간 축 duty 쓰기는 **ch0 alias** (같은 값→엣지 없음, 비용만 지불) — LA 의미 보존 장치
- `l` 명령의 간격은 skew 가 아니라 **커널 시간** (용어 혼용 금지)
