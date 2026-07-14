# Experiment — L298N 모터 MMIO Peripheral 통합 (VCU118)

## 목적
Step 1(순수 Vivado)에서 검증한 L298N PWM/방향 제어 로직을 Chipyard의
**Custom TileLink MMIO peripheral**로 포팅하여, Rocket 코어가 MMIO write로
모터 속도(duty)/방향/on-off를 제어하게 한다.

- 보드: VCU118 (xcvu9p-flga2104-2L-e), Vivado 2024.2, Ubuntu 24.04
- Chipyard 1.13.0 (Chisel 6.5.0), pbus 100MHz

## 설계

### MMIO 레지스터 맵 (base = 0x4000, 물리 주소)
| offset | 이름 | R/W | 의미 |
|--------|------|-----|------|
| 0x00 | CTRL | RW | bit0=enable(1=구동/0=정지), bit1=direction(0=정회전/1=역회전) |
| 0x04 | DUTY | RW | PWM high 클럭수 (0 ~ period-1) |
| 0x08 | PERIOD | RW | PWM 주기 클럭수. **PWM주파수 = 100MHz / period** |
| 0x0C | COUNT | R | 살아있는 PWM 카운터 (디버그) |

- 기본값: period=5000(→20kHz), duty=2500(→50%). Step1(300MHz/15000)과 동일 주파수를 100MHz 버스 기준으로 환산.

### PWM 로직 (Step1 Verilog → Chisel 포팅)
```
count: period에서 wrap하는 카운터
pwm  = count < duty
ena  = enable & pwm          # 속도
in1  = enable & ~direction   # 방향
in2  = enable &  direction
# enable=0 → 셋 다 0 (모터 정지)
```

### 핀 매핑 (PMOD J53, Step1 확정 = fpga-shells 셸 정의와 일치)
| 신호 | FPGA 핀 | IOSTANDARD | J53 |
|------|---------|-----------|-----|
| motor_ena | N28 | LVCMOS12 | J53.1 |
| motor_in1 | M30 | LVCMOS12 | J53.3 |
| motor_in2 | N30 | LVCMOS12 | J53.5 |
- J53 뱅크 = 1.2V → LVCMOS12 (커넥터가 레벨시프터로 3.3V 출력 → L298N 구동 OK)
- J52는 SD(SPI)가 점유 → 모터는 J53만 사용
- 셸 확인: `VCU118NewShell.scala:250` `PMOD_J53 -> Seq(N30,L31,P29,N28,M30)`, `:258` LVCMOS12

### 전원 (Step1과 동일)
- 모터전원: 18650 2직렬(7.4V) → L298N VMS(+12V 단자), 5V-EN 점퍼 꽂음
- **GND 공통 필수**: 배터리(−) + L298N GND + J53 GND

## 빌드 방법
```bash
cd ~/chipyard
source ./env.sh                                                    # RISCV 환경 (필수)
# 1) 빠른 검증 (엘라보레이션만, 수분)
make -C fpga SUB_PROJECT=vcu118 CONFIG=RocketMotorVCU118Config firrtl
# 2) 비트스트림 (Vivado 배치모드, 1~3시간, GUI 안 뜸)
make -C fpga SUB_PROJECT=vcu118 CONFIG=RocketMotorVCU118Config bitstream
```

## 검증 로그
- **2026-07-03 firrtl 엘라보레이션 통과** ✅
  - `.fir` 생성, 에러 0 (경고 2 = rocket-chip FIFOFixer, 무관)
  - RTL top에 motor_ena/in1/in2 + motor_port 확인
  - 수정: `suggestName("motor")` → `"motor_port"` (coupleTo 이름과 충돌 해소)
- **2026-07-03 bitstream 빌드 성공** ✅ (`VCU118FPGATestHarness.bit`, 27MB)
  - 타이밍: "All user specified timing constraints are met" (Setup 0 / Hold 0 failing)
  - 최종 XDC에 핀 제약 확인: motor_ena→N28, motor_in1→M30, motor_in2→N30 (모두 LVCMOS12)
  - **주파수 75MHz** (아래 이슈 참고). PWM 기본 = 75MHz/5000 = **15kHz**
- **2026-07-04 RTL 시뮬(verilator) 전 경로 검증 통과** ✅ (상세: `report/26-07-04.md`)
  - 시뮬용 `MotorRocketConfig`(AbstractConfig 기반, HTIF 있음) + 종료 테스트 `tests/motor-sim.c` 신규.
  - SW 자가검증 PASS: MMIO 라이트백(PERIOD/DUTY/CTRL) + COUNT 0~19 wrap.
  - VCD 파형: 정회전(in1=1,in2=0)/역회전(in1=0,in2=1) 스왑, **ena duty 25%(=5/20) 정확**, enable=0 시 셋 다 0.
  - 결론: 주소디코드→regmap→PWM→출력핀 디지털 경로 전부 옳음. 남은 건 물리(핀/전원/배선)뿐.
- **2026-07-13 실제 모터 회전 성공 (개루프)** ✅ — JTAG 프로그램 → SD 리눅스 부팅 → `/media/motor_linux 5000 0`.
  - **50%(duty=2500)는 약해서 안 돎 → 100%(duty=5000=period)로 회전.** duty는 런타임 인자라 재빌드 불필요.
  - 전 체인 실증: `/dev/mem` write → MMIO → regmap → PWM → J53(N28) → L298N → 모터. 상세: `report/26-07-13.md`.

### 빌드 이슈 & 해결 (3번 만에 성공)
| 시도 | 결과 | 원인 | 조치 |
|------|------|------|------|
| 1 (100MHz) | 합성·P&R·DRC 통과, **타이밍 -0.184ns 실패** | 100MHz 메인클럭 setup 위반 (330 endpoints, hold는 통과) | `WithFPGAFreq75MHz` 추가 (Configs.scala) |
| 2 (75MHz 증분) | **Vivado 파일 없음 에러** | 주파수 변경으로 RTL 재생성됐으나 매니페스트가 옛 파일(`AsyncResetRegVec_w14`) 참조 (증분빌드 불일치) | `generated-src/<config>` 통째 삭제 |
| 3 (75MHz clean) | **성공** ✅ | — | — |

교훈:
- **setup 타이밍 실패 → 주파수 낮추기** (hold 실패였다면 주파수 무관, 다른 조치 필요).
- **config 바꾼 뒤 빌드 실패하면 `generated-src/<config>` 삭제 후 clean 재빌드** (증분빌드가 옛/새 collateral 섞어 매니페스트 깨짐).

## 모터 구동 절차 (bitstream 후)
JTAG 프로그램 후 OpenOCD+GDB로 레지스터 직접 write (베어메탈, 프로그램 불필요):
```
(gdb) set *0x4008 = 5000    # PERIOD (20kHz)
(gdb) set *0x4004 = 2500    # DUTY (50%)
(gdb) set *0x4000 = 1       # CTRL: enable=1, dir=0 (정회전)
# 정지:  set *0x4000 = 0
# 역회전: set *0x4000 = 3   (enable=1, dir=1)
# 속도업: set *0x4004 = 4000
```
확인: 모터 회전 + (로직 애널라이저로) N28에 20kHz PWM.

## 구동 방식 결정: 리눅스 via SD (베어메탈 아님)
- 연구실 인프라 = 비트스트림 빌드 + SD 리눅스 부팅. **OpenOCD/JTAG 베어메탈 세팅 없음.**
- 그래서 모터는 **리눅스 유저공간에서 `/dev/mem`으로 0x4000 직접 제어** (드라이버 불필요).
  - 프로그램: `software/motor-linux/motor.c` → `riscv64-unknown-linux-gnu-gcc -static` 로 빌드
  - 또는 busybox `devmem 0x4000 32 1`
- 참고: 부트롬(sdboot)이 SD 섹터34에서 payload 로드→0x80000000 점프. **DTB는 부트롬(비트스트림)에서 나와** 리눅스에 a1로 전달 → firemarshal 이미지는 config-agnostic (UART baud 자동 매칭).

### 리눅스 부팅 위한 필수 수정 (2026-07-03)
1. **부트롬 SPI_CLK=400** (`sdboot/sd.c`): 25000이면 SD 인식 실패. 400=400kHz(SD init 규격 ≤400kHz).
   - 부트롬은 비트스트림 BRAM에 구워지므로 **비트스트림 재빌드 필요**. sdboot.bin이 stale(Sep-10)이라 `make -C sdboot clean` + generated-src clean 후 재빌드.
   - **완료** ✅ 재빌드 비트스트림(14:43): 타이밍 met, SPI_CLK=400 부트롬, 모터핀 XDC 확인.
2. **firemarshal 리눅스 이미지 빌드 — 3개 이슈 해결 후 완료** ✅ (`./marshal build` → `./marshal install -t prototype`)
   - **(a) buildroot toolchain strict check exit 1**: conda 툴체인에 gfortran/OpenMP가 있는데 미선언.
     → `boards/prototype/base-workloads/br-base/buildroot-config`에 `BR2_TOOLCHAIN_EXTERNAL_FORTRAN=y`, `BR2_TOOLCHAIN_EXTERNAL_OPENMP=y` 추가.
   - **(b) guestmount 실패**: libguestfs가 `/boot/vmlinuz-*`(0600)를 못 읽어 appliance 부팅 실패.
     → `sudo chmod 0644 /boot/vmlinuz-*` (호스트 커널 읽기 허용).
   - **(c) SD가 커널에 안 잡힘 (치명적)**: `linux-config`에 `# CONFIG_MMC is not set`, ext4 없음.
     → `CONFIG_MMC=y`, `CONFIG_MMC_BLOCK=y`, `CONFIG_MMC_SPI=y`(SPI-SD), `CONFIG_SPI_SIFIVE=y`, `CONFIG_EXT4_FS=y` 추가. (문서 주의사항#2)
   - **(d) root 비번**: `BR2_TARGET_GENERIC_ROOT_PASSWD="fpga"` → `""` (문서 주의사항#1, 빈 비번 로그인).
   - 산출물: `images/prototype/br-base/br-base-bin-nodisk-flat` (28MB, 커널+initramfs rootfs, 0x80000000 로드용 raw).
   - 교훈: config 바꾼 뒤 커널이 재컴파일되는지 vmlinux 시각으로 검증 (firemarshal 증분이 불안정하면 문서 주의사항#3 clean).

## 열린 항목 / 다음 실험
- 핀 충돌(SD SPI vs J53) — bitstream 단계 XDC에서 최종 검증
- 모터 B(2채널) 확장: MotorParams에 채널 파라미터화
- 베어메탈 `tests/motor.c` 정리 (단, 현 config는 SerialTLKey=Nil이라 HTIF printf 안 나옴)
- Linux char device 드라이버 (firemarshal + /dev/mem 또는 커스텀 드라이버)
