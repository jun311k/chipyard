# 베어메탈 모터 모니터 (VCU118)

L298N 모터 MMIO peripheral을 **OS 없이** 시리얼로 조작하는 대화형 모니터.
2모터 브링업/계측 도구. 2026-09-03 엔코더 모터(JGA25-370) 도착으로 encpos 가 실제 값을 낸다.

- 대상 config: **`RocketMotorBaremetalVCU118Config`**
- 모터 peripheral: `generators/chipyard/src/main/scala/example/MotorControl.scala` (2채널)
- FPGA 핀: PMOD **J53** 8핀 — 채널당 in1/in2 출력 + encA/encB 입력 (`fpga/src/main/scala/vcu118/HarnessBinders.scala`)

## 왜 모니터인가

프로그램을 SD로 올리는 구조라 C를 고칠 때마다 SD를 뽑아서 dd하고 다시 꽂아야 한다.
그런데 실물 브링업에서 실제로 하는 일의 대부분은 **"얼마나 세게 줘야 도는가"를 찾는 값 탐색**이다.
(2026-07-13 실측: duty 50%로는 안 돌고 100%에서 돌았다.)

값을 시리얼로 바꿀 수 있으면 그 탐색에 SD 재굽기가 필요 없다. **로직**을 바꿀 때만 다시 굽는다.

## 빌드

```bash
cd ~/chipyard && source env.sh
make -C software/motor-baremetal
# → software/motor-baremetal/build/monitor.bin  (약 5.5KB)
```

> 링커가 내는 `LOAD segment with RWX permissions` 경고는 정상이다.
> MMU/PMP를 안 쓰는 flat 이미지라 텍스트/데이터가 한 세그먼트에 들어간다.

`CPU_HZ`는 config 주파수(`WithFPGAFreq75MHz`)에 맞춘 75MHz가 기본값이다.
주파수를 바꾸면 `make CPU_HZ=...`로 같이 맞출 것. 틀려도 **스윕 간격만 어긋나고 동작은 안 깨진다.**

## SD에 굽기

```bash
sudo bash software/motor-baremetal/burn.sh
```

부트롬(sdboot)이 **섹터 34**부터 payload를 `0x80000000`으로 복사하고 점프한다.
리눅스 때와 달리 p2(ext4)는 안 쓴다.

> ⚠ p1을 덮어쓰므로 **리눅스 부트 payload는 지워진다.** 리눅스로 돌아가려면
> `report/burn_sd.sh`로 다시 구우면 된다 (단, 그건 `RocketMotorVCU118Config` 비트스트림용 —
> 아래 "부팅 시간" 참고).

## 실행

1. SD 삽입 → `.bit` JTAG 프로그램
2. 시리얼 콘솔 **115200 8N1** (`picocom -b 115200 /dev/ttyUSB<n>`)
   VCU118의 FTDI는 인터페이스가 여러 개라 `/dev/ttyUSB0~3` 중 하나다.
3. 부트롬이 `INIT` → `LOADING` → `BOOT`를 찍고 나면 프롬프트가 뜬다:

```
=== motor baremetal monitor ===
  motor@0x4000  2 ch  stride 0x20
  cpu 75000000 Hz, period 5000 -> f_pwm 15000 Hz
  all channels stopped. '?' for help.
motor>
```

## 명령

| 명령 | 설명 |
|---|---|
| `?` | 도움말 |
| `i` | 전 채널 상태 (en/dir/duty/period/pwmcnt/encpos) |
| `p <val>` | PERIOD 설정 (전 채널). `f_pwm = 75MHz / val` |
| `d <ch> <val>` | DUTY 설정 |
| `e <ch> <dir>` | 구동 시작. `dir` 0=정회전, 1=역회전 |
| `o [ch]` | 정지. **인자 없으면 전 채널** |
| `s <ch> <lo> <hi> <step>` | duty 스윕 — **돌기 시작하면 아무 키나** 누르면 그 지점에서 멈춘다 |
| `r <addr>` | MMIO 32비트 읽기 (예: `r 0x4000`) |
| `w <addr> <val>` | MMIO 32비트 쓰기 |

숫자는 10진수, `0x` 접두사면 16진수.

> `r`/`w`는 주소를 검사하지 않는다. 매핑 안 된 주소를 찌르면 버스가 멈출 수 있다.

## 첫 브링업 순서 (권장)

전원을 넣기 전에 **배터리 커넥터를 손 닿는 곳에** 두고 시작할 것.
watchdog failsafe는 아직 없어서, 프로그램이 뻗으면 마지막 duty로 계속 돈다.

```
motor> i                      # 레지스터가 읽히는지부터 (pwmcnt 가 매번 달라야 살아있는 것)
motor> r 0x4000               # 필요하면 raw 로도 확인
motor> s 0 1000 5000 250      # ch0 최소 구동 duty 탐색 → 돌기 시작하면 아무 키나
motor> d 0 <찾은값>
motor> e 0 0                  # 정회전
motor> e 0 1                  # 역회전 (in1/in2 스왑 확인)
motor> o                      # 전부 정지
motor> s 1 1000 5000 250      # ch1 도 같은 순서로
motor> e 0 0                  # 마지막에 양쪽 동시 구동
motor> e 1 1
motor> i
motor> o
```

`pwmcnt`가 매번 다른 값이면 peripheral이 살아 있는 것이다 — **모터가 안 돌 때 배선 문제인지
디지털 경로 문제인지 가르는 가장 빠른 판단 기준**이다.

## 알아둘 것

**배선 (2026-09-03 이후 비트스트림).** ENA/ENB 는 FPGA 로 안 나간다 —
**L298N 모듈의 ENA/ENB 점퍼를 5V 에 꽂아 두고** PWM 은 IN1/IN2 에 실린다.
enable=0 이면 IN1=IN2=0 이라 코스트가 아니라 **브레이크**다.

| J53 | ch0 (윗줄) | J53 | ch1 (아랫줄) |
|---|---|---|---|
| .1 | IN1 (N28) | .2 | IN1 (P29) |
| .3 | IN2 (M30) | .4 | IN2 (L31) |
| .5 | 엔코더 A (N30) | .6 | 엔코더 A (M31) |
| .7 | 엔코더 B (P30) | .8 | 엔코더 B (R29) |
| .9/.10 | GND | .11/.12 | 3.3V (엔코더 전원) |

엔코더 전원은 **3.3V** 로 (5V 금지 — J53 앞 레벨시프터 상한). JGA25-370 은 11 PPR × 4 = 44
카운트/모터축 1회전, 출력축은 여기에 감속비를 곱한다.
비트스트림이 예전(tie-off) 것이면 `encpos` 는 항상 0 이다.

**duty는 period에서 포화한다.** `duty >= period`면 항상 HIGH(100%)다.
기본 period=5000이므로 duty 5000이 100%.

**부팅 시간은 부트롬이 읽는 payload 크기가 결정한다.** 실제 payload 크기를 모르므로
`PAYLOAD_SIZE_B`만큼 무조건 복사하기 때문이다. 400kHz SPI 기준:

| config | PAYLOAD_SIZE_B | 부팅 |
|---|---|---|
| `RocketMotorVCU118Config` (리눅스) | 30MiB | ~10분 |
| `RocketMotorBaremetalVCU118Config` | 1MiB | ~20초 |

**printf는 UART로 나간다.** 이 config는 `SerialTLKey=Nil`이라 HTIF가 없어서
libgloss의 `htif_nano` printf를 쓰면 tohost에 쓰고 fromhost를 폴링하다 **그냥 멈춘다.**
그래서 `uart.h`/`uart.c`로 UART(0x64000000)를 직접 쓴다.
`kputc`는 부트롬 구현(`sdboot/kprintf.h`)을 그대로 가져왔고, 포맷터만 새로 썼다
(부트롬 것은 `%x/%s/%c`만 지원해서 `%d`가 없다).

**아무것도 안 찍히면** 부트롬 메시지(`INIT`)부터 나오는지 볼 것.
그것도 없으면 시리얼 포트/보드레이트 문제이고, 부트롬 메시지는 나오는데 프롬프트가 없으면
payload 로드나 점프 문제다.

## 파일

| 파일 | |
|---|---|
| `monitor.c` | 명령 파싱 + 모터 레지스터 조작 |
| `uart.h` / `uart.c` | UART 직접 제어 + 최소 printf (`%d %u %x %s %c`, 폭 지정, `l`) |
| `head.S` | 스타트업 (hart0만 진행 → gp/sp → .bss 클리어 → main) |
| `monitor.lds` | 0x80000000 링크, `.text.init`을 맨 앞에 |
| `burn.sh` | SD 섹터34에 굽기 (안전검사 포함) |

## `vec` 위치 제어 및 CSV 계측 (50 MHz)

`sx`(scalar), `vx`(RVV), `cx`(custom VFPID)를 한 비트스트림에서 실행하려면
`RocketMotorSaturnVCU118Config`와 `vec.bin`을 사용한다. 세 모드는 1 ms마다
각각 32축을 계산한다. 축 0/31에 실물 ch0/ch1을 연결하고, 축 1~30에는
RAM에서 만든 속도 입력과 축별 PID 상태를 사용한다.

```bash
cd ~/chipyard
source env.sh
make -C software/motor-baremetal MAIN=vec CPU_HZ=50000000
```

모터 전원을 끈 상태에서 기존 VCU118용 SD 카드를 PC에 연결한다. `burn.sh`는
`/dev/mmcblk0p1`의 시작 섹터가 34인지 확인하고, 확인 입력을 받은 뒤 기존 부트
payload를 덮어쓴다. 보관해야 할 기존 부트 payload가 있으면 먼저 백업한다.

```bash
sudo bash software/motor-baremetal/burn.sh software/motor-baremetal/build/vec.bin
```

SD 카드를 VCU118에 다시 꽂고 기존 비트스트림을 JTAG로 로드한다.

```bash
vivado -mode batch -source fpga/program_motor.tcl -tclargs RocketMotorSaturnVCU118Config
screen -L -Logfile vec-uart.log /dev/ttyUSB1 115200
```

`/dev/ttyUSB1`은 이 보드에서 확인한 콘솔 포트다. USB 번호가 바뀌면
`/dev/serial/by-id/`의 CP2105 `if01`을 확인한다. 이 비트스트림의 부트롬은
400 kHz SPI로 30 MiB를 읽으므로 `LOADING`에 약 10분이 걸릴 수 있다.

`motor>`에서 `i`로 상태를 확인한다. 이동 명령은 출력축 기준 상대 각도를 도 단위로
받으며 소수 셋째 자리까지 입력할 수 있다. `0`은 해당 모터를 비활성화한다. 예를 들어
`sx 90 90 10`은 두 모터를 각각 `+90°` 이동시킨다. 마지막 `10`은 초 단위 타임아웃이다.
각도는 명목상 출력축 한 바퀴당 4,532카운트(11 PPR × 4 × 103)로 환산한다.
목표 허용 오차는 ±8카운트(약 ±0.64°)다. `vx`와 `cx`도 같은 인자를 받는다.

`ox 90 90 10`은 PID를 끈 비교 모드다. 같은 상대 위치를 목표로 각 모터에 방향별
60% 고정 PWM을 적용하고, 해당 축이 목표 허용 범위에 진입하거나 그 경계를 통과하면
그 축을 끈다. 엔코더는 위치·속도 기록과 이 정지 판단에 쓰인다. `ox`에는 속도 목표와
PID 게인이 없으므로 CSV의 `cmd` 열과 요약의 `PID axis updates`가 0이다.

제어 루프는 1 kHz이며 두 채널을 10 ms마다 RAM에 기록한다. 모터가 멈추면 UART에
`TRACE_BEGIN`과 `TRACE_END` 사이로 CSV를 출력한다. `t_us`는 `mcycle` 기준 경과
시간, `pos/goal/err`는 엔코더 카운트, `speed/cmd`는 counts/s, `duty`는 방향을
포함한 PWM 카운트다. `rel_pos_mdeg`와 `rel_goal_mdeg`는 시작 위치 기준 실제 위치와
카운트로 환산된 목표 위치를 0.001도 단위로 제공한다. `stopped=1` 행은 최종 위치와
정지 출력(0)을 기록한다. 첫 `stopped=1` 행은 정지 직후 샘플이며, 이후 300 ms 동안
엔코더 위치와 속도를 계속 수집한다. CSV 뒤의 요약에는 PID 연산과 전체 루프의
사이클, `overruns`, 축별 상태 갱신 합계가 표시된다.
