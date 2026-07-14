# 핸드오프 프롬프트 — RISC-V SoC 커스텀 모터제어 peripheral: 엔코더 폐루프 확장

> 이 문서는 다른 채팅방에 그대로 붙여넣어 이어가기 위한 컨텍스트 프롬프트다.
> 앞부분(실시간/제어루프 분석)은 지난 논의 정리, 뒷부분(모터 사양·다음 목표)은 이번에 확정된 내용.

너는 Chipyard/RISC-V SoC + FPGA + 임베디드 제어를 아는 어시스턴트야.
아래는 다른 채팅에서 진행해온 프로젝트의 현재 상태이자, 이번에 확정된 실물 모터
사양이다. 이걸 전제로 이어서 논의하고 싶다.

---

## 1. 시스템 개요
- 보드: VCU118 (xcvu9p), Vivado 2024.2, Ubuntu 24.04
- Chipyard 1.13.0 (Chisel 6.5.0), Rocket 코어(**싱글코어**), pbus. (트리에 Saturn RVV 벡터유닛 존재)
- 커스텀 TileLink MMIO peripheral로 **L298N + DC모터** 제어
  (`generators/chipyard/src/main/scala/example/MotorControl.scala`, package `chipyard.example`)

## 2. 모터 peripheral 설계 (검증 완료)
- 레지스터맵 (base=0x4000, 물리주소):
  - `0x00 CTRL` : bit0=enable, bit1=direction
  - `0x04 DUTY` : PWM high 클럭수
  - `0x08 PERIOD` : PWM 주기 클럭수 (f_pwm = clk/period)
  - `0x0C COUNT` : RO, 살아있는 카운터
- `pwmWidth=16` (duty/period/count 폭. MMIO 접근은 32비트지만 저장은 16비트 — 모터 PWM
  범위엔 충분, 파라미터라 변경 용이). clk **75MHz** (100MHz는 타이밍 실패).
- PWM 로직: count가 period에서 wrap, `pwm=count<duty`,
  `ena=enable&pwm`, `in1=enable&~dir`, `in2=enable&dir` (enable=0이면 셋 다 0).
- 출력핀: N28/M30/N30 (LVCMOS12), PMOD **J53** → L298N.

## 3. 지금까지 한 것
- 비트스트림 빌드/타이밍 met (75MHz, SPI_CLK=400 부트롬).
- 구동 방식: 베어메탈+JTAG가 아니라 **SD 리눅스 부팅**(firemarshal) → 유저공간에서
  `/dev/mem` mmap으로 0x4000 제어 (`software/motor-linux/motor.c`). SD 포팅은 미완.
- **RTL 시뮬(verilator) 전 경로 검증 통과**:
  - 시뮬용 config `MotorRocketConfig` (AbstractConfig 기반 = HTIF 있어 printf/종료 됨.
    FPGA config는 `SerialTLKey=Nil`이라 안 됨), 종료 테스트 `tests/motor-sim.c`.
  - 검증됨: MMIO 라이트백(주소디코드+regmap), COUNT 라이브니스,
    PWM duty 25%(=5/20) 정확, 방향 비트가 in1/in2 스왑, enable 게이팅.
  - 단, 데이터 무결성은 작은 값 3개만 확인(전 16비트 패턴 스윕은 미실시).

## 4. 견고한 IP화 로드맵 (합의된 방향)
"돈다"(개루프)를 넘어 **큰 시스템이 믿고 쓸 재사용 모터제어 IP**로:
1. **안전 실패대응(watchdog failsafe)**: CPU가 갱신 안 하면 모터 자동 정지 (HW 독립)
2. **다채널 확장** (MotorParams 채널 파라미터화)
3. **소프트 가감속 ramp**
4. **Linux char device 드라이버** (raw /dev/mem 탈피)
5. **폐루프 대비 설계 + 시뮬 증명** (모터+엔코더 모델로 PID)
6. **검증 스위트 확장**

## 5. 제어 루프 배치 / 실시간 분석 (지난 논의 결론)
- **핵심 판정식**: `WCET(최악실행시간) + 지터 < 제어주기(deadline)`. 모터 속도루프는 보통
  0.5~2kHz(수백µs~ms). PID 연산은 µs 단위라 **연산시간이 deadline을 깨는 일은 거의 없음** —
  진짜 위협은 **비결정성**(OS·자원경합·루프틱 지터)이다.
- **tight coupling은 실시간에 유리**: 버스 라운드트립/경합을 없애 지터↓. 반대로 loose(MMIO)
  가속기는 write→poll→read 왕복이 경합에 흔들려 지터↑.
- **시간척도 분리(정석)**: 빠른 안쪽 루프(PWM/전류)=**HW**, 느리고 무거운 바깥 루프
  (속도 PID·N채널 일괄)=**CPU**(필요시 RT커널/전용코어/베어메탈).
- **이 SoC 특수사정(싱글코어)**: "코어 격리(isolcpus)"는 불가 →
  **PREEMPT_RT + SCHED_FIFO**로 결정성 확보, 또는 아예 **PID를 HW로 내리는** 방향.
- **VPU(Saturn RVV)는 PID에 쓰지 않기로 결론**: 인파이프라인 통합이라 결정성 이득 없고
  워킹셋도 작음(단일/소수 PID). 스칼라 정수/고정소수점 PID가 맞음.
  (VPU가 값어치 하는 경우는 수십 채널 SIMD 일괄이나 MPC/칼만 같은 무거운 제어일 때.)
- **층 구조 결론**: `[HW peripheral: PWM / 틱IRQ / watchdog / 쿼드러처 디코더]`
  + `[Linux 유저공간: setpoint 갱신·상위 조율]`. failsafe watchdog은 HW 독립.
- **목표**: 두 모터를 독립 구동 + 각 엔코더로 속도 읽어 **폐루프 PID** (2채널 벤치 실험).

---

## 6. 확정된 실물 모터 (이번에 구매)
- 제품: **GGM KGC ∅37 5W DC12-24V 기어드모터 + 엔코더부착**
  (KGC-KD3448-E 시리즈, 신용모터 sym.or.kr), **2개** 주문, 당일발송, 개당 25,850원.
- 모델: **KGC-KD3448S1-E** (DC12V 표준품), **감속비 1/50**.
- 출력축: **90rpm**(무부하 기준), 정격토크 **2.6 kgf·cm**.
- 모터 전류: 무부하 150mA, 최대효율점 0.5A, **스톨 3.2A**
  (벤치 공회전이라 L298N OK, **스톨 상황만 회피**).
- 엔코더: **6선, 2채널 홀, 모터축 1턴당 10펄스(10 PPR), 오픈 컬렉터 출력**.
  - 6P 커넥터 핀맵: `1.MOTOR+  2.MOTOR-(CCW)  3.HALL Vcc(DC5~24V)  4.HALL GND
    5.HALL out(open collector)  6.HALL out`
  - **출력축 분해능 = 10 PPR × 4(양엣지) × 50(기어비) = 2000 카운트/출력축 1회전**.

## 7. 배선 전제 (확정)
- 구동: 기존 **L298N 그대로** (모터 2개를 2채널에 하나씩 독립 구동).
- 엔코더 전원: HALL Vcc는 5V 등으로 주되, 출력이 **오픈 컬렉터**이므로
  **풀업 저항(1~10kΩ)을 3.3V에 물려** A/B를 3.3V로 만들어 VCU118에 직결
  (레벨시프터 불필요). 필요 풀업 = 2채널 × 2모터 = **4개**.
- 전원: 18650 홀더(보호회로 있음). **2직렬 7.4V**로 시작 가능(정격 12V보다 느림),
  12V 근접 원하면 **3직렬 11.1V**.

## 8. 이번에 하고 싶은 것 (다음 목표)
모터 배송을 기다리는 동안, 하드웨어 없이 시뮬로 먼저 만들 수 있는
**쿼드러처 디코더를 peripheral에 추가하는 RTL 설계**부터 시작한다.
- 입력: A상/B상 (2채널, 3.3V 디지털). **양엣지 쿼드러처 디코딩(4× 카운팅)**,
  A/B 위상차로 방향 판별.
- PPR은 **파라미터화**(현재 10). 기어비 환산은 SW에서 상수로 처리
  (카운트 단위로 PID 돌리면 PPR/기어비 몰라도 폐루프 자체는 동작).
- 채널 구조: (PWM 출력 + A/B 입력) 쌍을 **2세트(=2모터)**. `MotorParams`로 파라미터화.
- 출력: 채널별 **카운터 값 + 방향**을 MMIO 레지스터맵에 노출(CPU가 읽기).
- 함께 고려: **다채널 레지스터맵 재설계**(채널별 뱅크), 그리고 지난 로드맵의
  **HW 틱 IRQ 생성기 / watchdog failsafe**.
- 검증: **verilator로 A/B 파형을 흉내** 내 카운트 증감·방향·엣지 정확성 확인.

## 9. 이어서 논의 시작점
먼저 `MotorControl.scala`에 쿼드러처 디코더를 붙이는 구조를 잡자:
1. **디코더 로직** (A/B 2FF 동기화 → 엣지검출 → 방향판별 → up/down 카운터)
2. **다채널 레지스터맵 확장** (채널별 CTRL/DUTY/PERIOD/COUNT + ENC_COUNT/ENC_DIR)
3. **verilator 테스트벤치** (A/B 시퀀스 생성 → 카운트 검증)

이 순서로 **Chisel 코드부터** 작성해줘.
