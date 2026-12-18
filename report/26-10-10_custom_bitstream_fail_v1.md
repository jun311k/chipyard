# 26-10-10 — custom_bitstream_fail_v1

## 목적

VCU118에서 `RocketMotorSaturnVCU118Config`(Saturn RVV + MotorControl +
VFPID custom unit) bitstream 생성이 실패한 원인을 기록하고, VFPID를 제외한
표준 RVV bitstream과 비교한다. 이 문서는 다음 RTL 재구성의 기준점이다.

## 구성 요약

| 구성 | VLEN / DLEN | VRF bank | VFPID | 결과 |
|---|---:|---:|---|---|
| `RocketMotorSaturnVCU118Config` | 512 / 256 | 2 | enabled | route 실패 |
| `RocketMotorRVVVCU118Config` | 512 / 256 | 4 (`refParams`) | disabled | bitstream 성공 |

두 구성 모두 MotorControl 2채널, 50 MHz, SBus 256-bit, SD baremetal boot
(payload 1 MiB)를 사용한다. 따라서 성공/실패 비교에서 가장 큰 RTL 차이는
VFPID custom issue/sequencer/execution path이지만, VRF bank 수 또한 다르므로
엄밀한 1:1 A/B 비교는 아니다.

## 시도한 내용

### 1. VFPID custom 구성 구현

- Saturn의 `CustomSequencer`, `CustomExecutionUnit`, custom issue queue를 추가했다.
- VFPID 명령은 4개의 f64 PID lane을 한 명령으로 계산한다.
- VFPID 결과는 기존 VRF pipe-write 경로에 추가 write client로 연결됐다.
- MotorControl peripheral은 PWM/in1/in2와 encoder position MMIO를 제공한다.
  이 peripheral은 작은 제어 블록이며 custom VFPID ↔ VRF의 256-bit 데이터 경로를
  직접 추가하지 않는다.

### 2. P&R 완화 시도

- `place_design -directive Explore`, `route_design -directive Explore`로 구현했다.
- VFPID configuration의 VRF bank를 기본 4에서 2로 줄였다.
- VRF bank를 분리하는 임시 Pblock floorplan도 시도했다.
- Pblock 시도는 일부 overlap을 크게 줄였지만 최종 legal route에는 도달하지 못했고,
  재사용 가능한 해법으로 채택하지 않았다. 현재 `place.tcl`과 `route.tcl`은
  기본 `Explore` 상태로 되돌려 두었다.

## VFPID custom bitstream 실패 결과

대상 로그:
[`vivado.log`](../fpga/generated-src/chipyard.fpga.vcu118.VCU118FPGATestHarness.RocketMotorSaturnVCU118Config/vivado.log)

### 배치 단계

배치와 physical optimization 직후에는 setup timing 추정치가 양수였다.

```text
Post Placement WNS = +0.520 ns, TNS = 0
```

따라서 최초 실패 원인은 “50 MHz 조합 경로가 배치 직후부터 느림”이 아니다.

### Route 단계

```text
초기 route : 223,972 unrouted nets, 34,498 node overlaps
추정 혼잡  : global/short level 6, timing level 6
중간 route : WNS = -3.363 ns, TNS = -12,455.730 ns
최종 route : 0 unrouted nets, 1,978 node overlaps
            1,610 signals failed to route
종료       : ERROR [Route 35-2] Design is not legally routed
소요 시간  : route_design elapsed 약 6시간 8분
```

즉, net 모두에 임시 route는 존재하지만 동일한 routing resource를 여러 net이
공유한 overlap이 남아 legal route가 아니다. 이 상태에서는 timing report가
좋아도 bitstream을 만들 수 없다.

### 최종 overlap의 성격

상위 overlap net은 대부분 다음 계층이다.

```text
.../vector_unit/vu/vrf/vrf_0/vrf_ext/Memory_reg[...]
.../vector_unit/vu/vrf/vrf_1/vrf_ext/Memory_reg[...]
```

한 개의 `vxufp_int/.../iter_write_bits_mask[...]`가 함께 보였지만, 지배적인
항목은 VRF의 분산 register-memory net이다. Motor PWM/encoder net은 상위
혼잡 목록에 없었다.

### 부수 경고

- UART/SDIO/JTAG의 `IOB TRUE` XDC가 Vivado 2024.2에서 top-level port를
  `all_fanin`에 넘기는 방식 때문에 일부 무시된다.
- UART TX register의 IOB packing 불가 경고와 JTAG TCK의
  `CLOCK_DEDICATED_ROUTE FALSE` 경고도 있다.
- 이 제약 경고들은 정리할 대상이지만, 이번 `route_design` 실패의 직접 원인은
  아니다. 직접 종료 원인은 route congestion/node overlap이다.

## VFPID enable flag 분리

VFPID를 configuration으로 켜고 끌 수 있도록 변경했다.

- [`VectorParams.enableVFPID`](../generators/saturn/src/main/scala/common/Parameters.scala)는
  기본값 `false`다.
- flag가 `false`이면 VFPID instruction decode, custom issue queue,
  `CustomSequencer`, `CustomExecutionUnit`, 전용 VRF read/write client,
  추가 VAT release port가 생성되지 않는다.
- flag가 `true`이면 기존 VFPID 경로를 유지한다.
- RVV-only config와 VFPID-on config는 FIRRTL 및 Verilog lowering을 모두 통과했다.

새 FPGA config:

```scala
class RocketMotorRVVVCU118Config extends Config(...)
```

위 config는 표준 RVV와 MotorControl만 포함한다. VFPID instruction을 실행하는
`f`, `u` firmware command는 이 bitstream에서 illegal instruction이므로 사용하지
않는다.

## RVV-only bitstream 결과

대상 config:
`RocketMotorRVVVCU118Config`

생성물:

```text
fpga/generated-src/chipyard.fpga.vcu118.VCU118FPGATestHarness.
RocketMotorRVVVCU118Config/obj/VCU118FPGATestHarness.bit
```

최종 timing report:

```text
WNS = +0.264 ns, TNS = 0
WHS = +0.004 ns, THS = 0
setup failing endpoints = 0
hold failing endpoints  = 0
All user specified timing constraints are met.
```

`write_bitstream completed successfully`까지 확인됐다.

이 결과는 **256-bit, VLEN=512인 표준 RVV와 MotorControl 자체는 VCU118에서
route/timing closure가 가능함**을 보인다. 따라서 custom VFPID path가 추가되며
기존 VRF 주변 placement/routing을 악화시키는 것이 현재 가장 강한 가설이다.
단, 두 구성의 VRF bank 수가 2와 4로 달라서 “VFPID 한 가지 요인만”의 증명은
아니다.

## 현재 보드 실행 절차

RVV-only bitstream에는 표준 RVV용 `vec.bin`을 50 MHz 기준으로 다시 빌드했다.

```bash
cd ~/chipyard
source env.sh
make -B -C software/motor-baremetal MAIN=vec CPU_HZ=50000000
sudo bash software/motor-baremetal/burn.sh software/motor-baremetal/build/vec.bin
vivado -mode batch -source fpga/program_motor.tcl \\
  -tclargs RocketMotorRVVVCU118Config
```

UART(115200 8N1)에서 먼저 `i`로 PWM/encoder 상태를 확인한 뒤, 실제 standard
RVV → MMIO PWM 경로는 `v 2`로 확인한다. `v`는 성능 계측용으로 1 kHz마다
setpoint를 바꾸며 약 5초 뒤 자동 정지하므로, 부드러운 폐루프 속도 제어 시연용은
아니다. 축을 공중에 띄운 상태에서 먼저 실행한다.

## 다음 권장 실험

1. RVV-only bitstream에서 `v 2`, `v 8`, `v 32`를 실행하여 표준 RVV와 PWM
   MMIO 경로를 실물에서 확인한다.
2. VFPID-on과 같은 `vrfBanking = 2`, `enableVFPID = false` config를 별도로
   만들어 controlled A/B P&R을 수행한다.
3. A/B에서 VFPID-on만 실패하면, `CustomExecutionUnit`의 read/writeback 및
   hazard/broadcast 구조를 pipeline/register-slice 관점에서 수술한다.
4. XDC의 IOB 제약 문법도 별도로 정리하되, 이 작업을 VFPID route 실패의
   해결책으로 혼동하지 않는다.
