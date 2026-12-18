# 2026-10-13 — VFPID 1 kHz 듀얼 모터 제어

## 1. 목적과 현재 상태

VCU118의 Rocket + Saturn RVV 환경에 VFPID custom instruction과 2채널
MotorControl을 통합했다. 초기 VFPID RTL은 전체 FPGA route congestion 때문에
bitstream 생성에 실패했으나, 연산 파이프라인과 VRF 접속을 재구성한 뒤 50 MHz
bitstream 생성에 성공했다.

현재 baremetal 펌웨어는 다음 세 가지 방식으로 동일한 1 kHz 듀얼 모터 위치 제어를
수행한다.

| 명령 | PID 계산 방식 | 실제 모터 lane |
|---|---|---|
| `sx` | scalar FP64 | lane0=ch0, lane1=ch1 |
| `vx` | standard RVV FP64, SoA | lane0=ch0, lane1=ch1 |
| `cx` | custom VFPID FP64, AoS | lane0=ch0, lane1=ch1 |

VFPID의 최소 작업 단위에 맞춰 세 방식 모두 4개 lane을 계산한다. lane2와 lane3은
입력과 gain이 0인 dummy다. 따라서 현재 비교에서 PID 작업량은 동일하며 계산 방식만
달라진다. 보드에서 세 방식 모두 모터가 정상적으로 움직이는 것을 확인했고, 눈으로
보이는 위치 제어 동작은 거의 동일했다.

## 2. VFPID RTL 재구성

### 2.1 이전 실패

초기 `RocketMotorSaturnVCU118Config`는 배치 후 WNS가 `+0.520 ns`였지만 route에서
1,978개 node overlap과 1,610개 route 실패 신호가 남았다. 실패 net은 주로 Saturn
VRF의 분산 register-memory 경로에 집중됐다. P&R directive와 임시 Pblock을 바꾸는
방법으로는 legal route에 도달하지 못했다.

상세 내용은 [26-10-10_custom_bitstream_fail_v1.md](26-10-10_custom_bitstream_fail_v1.md)에
기록했다.

### 2.2 변경한 구조

명령어 인코딩 `0x0e155257`, FP64 AoS 입력 배치, PID 식과 결과 배치는 유지했다.

- P/I/D가 겹쳐 실행되는 6단계 산술 파이프라인으로 재구성했다.
- 연산기 수를 하나로 줄이지 않았다. FP64 add/sub 5개와 multiply 5개를 사용하므로
  여러 모터 계산의 파이프라인 병렬성이 유지된다.
- 단계마다 이후 연산에 필요한 값만 전달해 넓은 전역 배선을 줄였다.
- 16개 output credit과 결과 queue를 두어 VRF writeback이 잠시 막혀도 완료된 PID
  결과가 유실되지 않게 했다.
- 명령 수락은 사용 가능한 credit에 의해 제한된다. 산술 파이프라인 자체는 고정
  지연 valid 파이프이며, 출력 queue가 VRF의 ready 지연을 흡수한다.
- VFPID 전용 256-bit VRF client를 제거하고 기존 permute read와 load long-latency
  write 입구를 공유하도록 바꿨다.
- 목적지 hazard는 64-bit bitmap으로 등록해 추적한다. VRF가 write를 수락한 뒤 내부
  버퍼에 보류하는 기간에도 hazard를 유지한다.
- `enableVFPID=false`인 RVV-only 구성에서는 custom queue, sequencer, execution unit이
  생성되지 않는다.

### 2.3 RTL 검증

- FP32·FP64 320건: 무작위 값, NaN, Inf, zero 포함
- 지연된 FP64 두 번째 element group 입력
- VRF writeback stall 및 16개 credit 소진/해제
- 32축 연속 입력의 결과 순서와 hazard 해제
- 2-bank 및 4-bank VRF 통합 경로
- FIRRTL elaboration과 Verilog lowering

FP64 연속 입력에서 첫 결과는 두 번째 element group 수락 뒤 21 cycle에 나왔다.
입력과 출력의 축 간격은 각각 2 cycle이었다. 한 연산을 끝낸 뒤 다음 모터를 시작하는
직렬 구조가 아니다.

동일한 VCU 단독 구현 조건에서 기존 RTL과 재구성 RTL은 다음과 같았다.

| 항목 | 기존 VCU | 재구성 VCU |
|---|---:|---:|
| CLB LUT | 20,698 | 13,519 |
| CLB register | 3,692 | 8,695 |
| DSP | 90 | 45 |
| 합성 후 WNS | +8.401 ns | +15.227 ns |
| 배선 후 WNS | +5.038 ns | +12.646 ns |
| 단독 route 오류 net | 0 | 0 |

상세 RTL 변경과 단독 구현 결과는
[26-10-10_vfpid_parallel_pipeline_v2.md](26-10-10_vfpid_parallel_pipeline_v2.md)에
기록했다.

## 3. 전체 VCU118 bitstream 결과

재구성 RTL로 `RocketMotorSaturnVCU118Config` 전체 구현과 bitstream 생성을 완료했다.

| 항목 | 결과 |
|---|---:|
| 목표 주파수 | 50 MHz |
| WNS | +0.161 ns |
| TNS | 0 ns |
| setup failing endpoints | 0 |
| WHS | +0.010 ns |
| THS | 0 ns |
| hold failing endpoints | 0 |
| DRC errors | 0 |
| bitstream | 생성 성공 |

Vivado 로그의 최종 결과는 `write_bitstream completed successfully`이며 모든 사용자
timing constraint를 만족한다.

```text
fpga/generated-src/chipyard.fpga.vcu118.VCU118FPGATestHarness.
RocketMotorSaturnVCU118Config/obj/VCU118FPGATestHarness.bit
```

## 4. 위치 제어 소프트웨어 변경 과정

### 4.1 초기 `x` 명령

처음에는 `x <ch> <delta> [sec] [Kp Ki Kd]`로 한 모터의 위치를 제어했다.
VFPID의 lane0만 실제 모터에 연결하고 lane1~3은 dummy로 사용했다. PID gain은
부동소수점 문자열 파서 없이 입력할 수 있도록 milli-unit 정수로 받았다.

이 구현의 `sec`는 목표 이동 시간이 아니라 최대 실행 시간이었다. 예를 들어 100 Hz
제어에서 `ticks=319`이면 약 3.19초에 허용 오차에 들어왔다는 뜻이며, timeout이
20초여도 목표에 먼저 도달하면 즉시 종료했다.

초기 실물 결과에서는 `delta=1000`, 허용 오차 `±8 counts` 조건에서 약 3.18~3.19초에
목표 오차 8 counts 이내로 들어왔다.

### 4.2 100 Hz에서 1 kHz로 변경

초기 실물 루프는 기존 속도 제어 코드의 `counts/10ms` 단위를 따라 100 Hz로 작성됐다.
성능 비교용 `c/v/f` 루프는 1 kHz였기 때문에 최종 위치 제어 비교도 1 kHz로 통일했다.

주기 상수만 바꾸면 적분과 미분의 물리적 의미가 달라지므로 다음을 함께 변경했다.

- 제어 주기: 1 kHz
- PID `dt`: 0.001초
- 속도 단위: `counts/s`
- 엔코더 속도: 10 ms 이동창, 1 ms마다 갱신
- 위치 오차에서 목표 속도로 변환: `1.0 counts/s per count`
- 최대 속도: 1,000 counts/s
- 최소 접근 속도: 100 counts/s
- 가속도 제한: 10,000 counts/s²
- 기본 inner speed PID: Kp=1.000, Ki=10.000, Kd=0.001

제어 중 UART로 문자열을 출력하면 1 ms deadline을 깨뜨릴 수 있다. 따라서 250 ms마다
상태를 메모리에 저장하고, 모터가 정지한 뒤 UART로 출력하도록 바꿨다.

### 4.3 scalar/RVV/VFPID 공통 명령

기존 벤치마크 명령을 제거하고 동일한 위치 외부 루프에서 PID 계산 방식만 바꾸는
세 명령으로 정리했다.

```text
sx <delta0> <delta1> [sec] [Kp_milli Ki_milli Kd_milli]
vx <delta0> <delta1> [sec] [Kp_milli Ki_milli Kd_milli]
cx <delta0> <delta1> [sec] [Kp_milli Ki_milli Kd_milli]
```

`sx`는 scalar, `vx`는 standard RVV, `cx`는 custom VFPID를 뜻한다. `sec`는 여전히
timeout이다. 기본 gain을 사용하려면 gain 인자를 생략한다.

```text
sx 200 200 5       # 두 모터를 각각 +200 counts
vx 200 -200 5      # ch0 +200, ch1 -200
cx 200 200 5       # VFPID로 두 모터 각각 +200
cx 200 0 5         # ch0만 +200, ch1 비활성
cx 1000 1000 10 1000 10000 1
```

마지막 예제의 실제 gain은 Kp=1.000, Ki=10.000, Kd=0.001이다. 이전 100 Hz 실험의
`100000 10000 10000`을 1 kHz 코드에 그대로 넣으면 Kp=100, Ki=10, Kd=10이 되어
특히 미분 항이 지나치게 커지므로 사용하지 않는다.

현재 남겨 둔 보조 명령은 다음뿐이다.

```text
h 또는 ?   도움말
i          두 MotorControl 채널 상태
o          두 모터 즉시 정지
```

## 5. 듀얼 모터 제어 흐름

한 번의 1 ms tick은 다음 순서로 진행된다.

```text
ch0/ch1 encoder 읽기
    ↓
10 ms 이동창 속도 계산
    ↓
각 채널의 위치 오차 → 목표 속도와 가속도 제한
    ↓
4-lane PID 1회 실행
  lane0 = ch0, lane1 = ch1, lane2~3 = dummy
    ↓
ch0/ch1 signed duty 연속 갱신
    ↓
남은 시간 busy wait, 1 kHz 유지
```

두 모터가 같은 tick에서 모두 목표 `±8 counts` 안에 들어오면 `reached`로 종료한다.
한 채널이 먼저 범위 안에 들어오면 해당 모터와 PID 상태를 정지·초기화한다. 다른
모터가 이동하는 동안 먼저 도착한 축이 다시 범위를 벗어나면 위치 제어를 재개한다.
`delta=0`인 채널은 처음부터 비활성으로 처리한다.

세 모드는 다음 공통 조건을 사용한다.

- 같은 encoder 입력 시점
- 같은 위치 외부 루프
- 같은 속도 추정과 제한값
- 같은 FP64 PID 식과 gain
- 같은 duty 변환과 종료 조건
- 같은 4-lane 작업량

따라서 실물 모터 동작이 동일하게 보이는 것은 정상이며, 기능적 동등성을 확인하는
결과다.

## 6. 현재 펌웨어와 검증

소스:

```text
software/motor-baremetal/vec.c
```

빌드:

```bash
cd ~/chipyard
source env.sh
make -C software/motor-baremetal MAIN=vec CPU_HZ=50000000
```

산출물:

```text
software/motor-baremetal/build/vec.bin
size   = 7,960 bytes
SHA256 = 411949a9a664785e19c9ba067cfcc0b9b414c08ea42e53eca159e9a8f213e720
```

확인한 항목:

- RV64IMAFDV cross compile 및 link 성공
- binary에 `sx/vx/cx` 명령 문자열 포함
- standard RVV 명령 포함
- custom VFPID opcode `0x0e155257` 포함
- 제거한 `c/v/f/k/l/r/u/x/e` 명령 문자열 없음
- 호스트 monitor test 120 checks, 0 failures
- 세 모드의 실물 모터 구동 확인

링커는 기존 `monitor.lds`의 RWX LOAD segment 경고를 출력하지만 binary 생성은
정상 완료된다. 이 경고는 이번 위치 제어 변경으로 새로 생긴 것이 아니다.

## 7. 성능 차이를 발표에서 보여주는 방법

세 방식이 모두 1 ms deadline보다 훨씬 빨리 끝나므로 모터 영상만으로 연산 성능 차이를
볼 수 없다. 발표에서는 영상과 계산 시간을 서로 다른 증거로 사용한다.

### 7.1 영상과 위치 데이터

영상과 위치 궤적은 다음을 증명한다.

- scalar, RVV, VFPID가 같은 제어 결과를 낸다.
- custom instruction을 사용해도 목표 위치와 안정성이 유지된다.
- 두 모터를 같은 제어 tick에서 처리할 수 있다.

### 7.2 펌웨어 cycle 측정

각 실행이 끝나면 다음 값을 출력한다.

```text
PID kernel min/max=... cyc
loop work min/max=... cyc
overruns=...
```

50 MHz에서는 1 cycle이 20 ns이고, 1 kHz의 한 주기는 50,000 cycle이다.

```text
PID 시간(ns) = kernel cycle × 20
제어 루프 CPU 점유율(%) = loop work cycle / 50,000 × 100
```

`PID kernel`은 연산 방식의 차이를, `loop work`는 encoder 읽기와 두 duty 쓰기까지
포함한 실제 제어 경로의 차이를 보여준다. 세 방식의 도달 시간과 최종 오차가 비슷하고
VFPID cycle만 작다면 “같은 결과를 더 적은 계산 시간으로 얻었다”는 결론이 성립한다.

### 7.3 로직 애널라이저 해석

현재 ch0와 ch1 duty write는 PID 계산이 끝난 뒤 공통 코드에서 연속 실행된다. 따라서
두 모터 PWM edge 사이의 간격을 측정해도 주로 두 MMIO write 간격이 보이며, scalar와
RVV와 VFPID의 계산 시간 차이를 직접 보여주지 않는다.

연산 시간을 외부에서 확인하려면 별도 측정에서 다음 범위만 strobe로 감싸야 한다.

```text
debug pin HIGH
controller_step(...)
debug pin LOW
```

이 펄스 폭을 로직 애널라이저로 측정하고 `mcycle`의 PID kernel cycle과 비교하면,
차이가 PID 연산 구간에서 결정된 값임을 교차 검증할 수 있다. 실제 제어 중 ch0→ch1
edge 간격과 kernel strobe 폭은 서로 다른 지표이므로 발표에서 같은 skew로 부르지
않는다.

### 7.4 기존 32축 참고 결과

이전 측정 펌웨어에서 얻은 32축, 50 MHz 참고값은 다음과 같다. 현재의 간소화된 듀얼
모터 펌웨어로 다시 측정한 값은 아니므로 최종 발표 표에는 신규 측정 여부를 표시해야
한다.

| 32축 PID kernel | cycle | 시간 |
|---|---:|---:|
| scalar | 915 | 18.30 µs |
| RVV SoA | 약 417, LA 역산 | 약 8.33 µs |
| VFPID, vfpid4×8 | 254 | 5.08 µs |

이 참고값에서 VFPID는 scalar 대비 약 3.6배 빨랐다. 전체 제어 루프에서는 순차 MMIO
읽기와 쓰기가 차이를 희석하므로 kernel 결과와 end-to-end 결과를 함께 제시해야 한다.

## 8. 다음 작업

1. 같은 이동량과 gain으로 `sx`, `vx`, `cx`를 각각 여러 번 실행한다.
2. 두 채널의 위치 궤적, 도달 시간, 최종 오차, overrun을 기록한다.
3. 각 모드의 `PID kernel min/max`와 `loop work min/max`를 표로 정리한다.
4. 기능 검증 후 `t <s|v|c> <axes>` 형태의 최소 측정 명령을 추가해
   4·8·16·32 가상 축 확장성을 다시 측정한다.
5. PID 호출 전후 전용 strobe를 추가해 로직 애널라이저와 `mcycle`을 교차 검증한다.
6. 발표에서는 “모터 동작 차이”보다 “동일한 제어 결과, 더 작은 계산 시간, 더 큰
   다축 확장 여유”를 핵심 결론으로 사용한다.

