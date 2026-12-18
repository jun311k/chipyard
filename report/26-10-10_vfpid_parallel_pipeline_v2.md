# VFPID 병렬 파이프라인 RTL 재구성

## 목적과 범위

기존 VFPID-on VCU118 구현은 [실패 기록](26-10-10_custom_bitstream_fail_v1.md)처럼 VRF 부근에서 legal route에 실패했다. 이번 변경은 명령어 인코딩, 입력 AoS 배치, PID 계산 순서와 결과 배치를 유지하면서 연산 경로와 VRF 접속을 재구성한다. 50 MHz 전체 bitstream 성공 여부는 전체 FPGA 구현 결과로 별도 판정해야 한다.

## 변경

- `CustomExecutionUnit`을 P/I/D가 겹쳐 실행되는 6단계 산술 파이프라인으로 교체했다. FP64 add/sub 5개, multiply 5개가 각기 매 사이클 새 입력을 받을 수 있다. 따라서 10개의 연산을 1개로 직렬화하지 않는다.
- 연산기마다 입력·raw 결과·round 결과 레지스터를 두고, 단계 간에는 이후 계산에 필요한 값만 넘긴다. 결과 대기에는 16개 credit을 예약해 VRF write가 잠시 막혀도 앞선 모터 계산을 보존한다.
- VCU의 256-bit VRF read/write 전용 client를 없애고 각각 permute read, load long-latency write client와 입구에서 공유한다. 연산 중 목적지 충돌은 64-bit 등록된 bitmap으로 추적한다. VRF bank가 write를 수락한 뒤 내부 버퍼에 보류하는 기간에도 hazard를 유지한다.
- `CustomSequencer`의 read 요청은 실제 issue 가능 시에만 보내고, read/write intent는 issue 시에만 제거한다. fast reciprocal 다음 명령의 dispatch도 유지한다.
- RVV-only 설정에서는 VFPID 관련 queue, sequencer, execution unit이 생성되지 않도록 기존 `enableVFPID` flag에 맞춰 backend 인스턴스를 조건부로 둔다.

## 기능 검증

- Verilator/chiseltest로 FP32·FP64 320건(무작위 값, NaN/Inf/zero 등), 지연된 FP64 두 번째 half, writeback stall을 검사했다.
- FP64 32축 연속 입력에서 첫 결과는 두 번째 EG 수락 뒤 21 cycle에 나왔다. 입력·출력 축 간격은 2 cycle이고, 최대 12축의 목적지 hazard가 동시에 살아 있었다. 즉, 모터 간 파이프라인 병렬성은 유지된다.
- writeback을 막아 16개 출력 credit을 모두 사용한 뒤 해제하는 테스트에서도 32축 결과가 순서대로 모두 기록되고 hazard가 해제됐다.
- 실제 sequencer–VCU–VRF를 연결한 2-bank 및 4-bank 테스트에서 read 중재, fast/non-fast reciprocal dispatch, pipe-write 충돌 및 내부 write 버퍼 hazard를 확인했다. FP32 통합 테스트에서는 결과 mask와 변경하지 않는 VRF lane을 확인했다. 합계 6개 테스트가 통과했다.
- `RocketMotorSaturnVCU118Config` 전체를 FIRRTL elaboration 및 Verilog lowering까지 통과시켰다.

테스트 환경의 Verilator 5.022 PCH 경로 문제 때문에 `MAKEFLAGS='VK_PCH_I_FAST= VK_PCH_I_SLOW='`를 지정해 실행했다. 이는 테스트 도구의 빌드 옵션이며 RTL 변경은 아니다.

## 단독 VCU 합성·배선 비교

Vivado 2024.2, `xcvu9p-flga2104-2L-e`, 20 ns clock의 out-of-context 구현에서 기존 RTL snapshot과 새 RTL을 같은 절차로 비교했다. 이 수치는 전체 SoC의 VRF 혼잡 및 모든 입출력 경로를 포함하지 않는다.

| 항목 | 기존 VCU | 병렬 재구성 VCU |
|---|---:|---:|
| CLB LUT | 20,698 | 13,519 |
| CLB register | 3,692 | 8,695 |
| DSP | 90 | 45 |
| 합성 후 WNS | +8.401 ns | +15.227 ns |
| 배선 후 WNS | +5.038 ns | +12.646 ns |
| 단독 route 오류 net | 0 | 0 |

새 VCU 단독 구현은 `route_design`이 완료됐고 routable net 23,822개가 모두 배선됐으며 route 오류는 0개였다. 단독 배치·배선과 전체 FPGA bitstream 결과는 구분해서 판단해야 한다. 특히 기존 전체 route 실패가 VRF 분산 memory net에서 발생했으므로 VCU 단독 실험만으로 해결을 단정할 수 없다. 전체 VCU118 50 MHz P&R과 bitstream은 아직 실행하지 않았다.
