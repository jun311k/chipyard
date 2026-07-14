// L298N 모터 MMIO peripheral **시뮬용** 베어메탈 테스트 (MotorRocketConfig)
//
// tests/motor.c 는 무한루프(while(1))라 시뮬에서 종료 안 됨 → 이 파일은 종료·자가검증 버전.
// AbstractConfig 기반 config라 HTIF printf/tohost 종료가 동작한다.
//
// 검증 내용:
//   1) MMIO 라이트백  : PERIOD/DUTY/CTRL은 RW라 다시 읽으면 쓴 값 (주소 디코드+regmap 검증)
//   2) COUNT 라이브니스: 카운터가 돌고 period 미만으로 wrap 하는지 (PWM 카운터 검증)
//   3) 방향/정지 토글 : VCD에서 in1/in2 스왑, enable=0 시 출력 0 확인용 자극
//
// 레지스터: 0x4000 CTRL(bit0=en,bit1=dir), 0x4004 DUTY, 0x4008 PERIOD, 0x400C COUNT(RO)
// PWM 실제 duty(=ena high 비율)는 소프트웨어로 못 읽음(출력핀) → VCD 파형으로 확인.

#include "mmio.h"

#define MOTOR_BASE   0x4000L
#define MOTOR_CTRL   (MOTOR_BASE + 0x00)
#define MOTOR_DUTY   (MOTOR_BASE + 0x04)
#define MOTOR_PERIOD (MOTOR_BASE + 0x08)
#define MOTOR_COUNT  (MOTOR_BASE + 0x0C)

#define EN  (1u << 0)   // enable
#define DIR (1u << 1)   // direction (0=정회전, 1=역회전)

static void nops(volatile int n) { while (n--) asm volatile("nop"); }

int main(void)
{
  int fail = 0;
  uint32_t period = 20, duty = 5;   // 25% duty, 짧은 주기 → VCD에 PWM 주기 많이 캡처

  reg_write32(MOTOR_PERIOD, period);
  reg_write32(MOTOR_DUTY,   duty);
  reg_write32(MOTOR_CTRL,   EN);    // enable, 정회전

  // ---- 1) MMIO 라이트백 검증 (주소 디코드 + regmap) ----
  uint32_t rp = reg_read32(MOTOR_PERIOD);
  uint32_t rd = reg_read32(MOTOR_DUTY);
  uint32_t rc = reg_read32(MOTOR_CTRL) & 0x3;
  printf("readback: PERIOD=%u DUTY=%u CTRL=%u\n", rp, rd, rc);
  if (rp != period) { printf("FAIL: PERIOD readback %u != %u\n", rp, period); fail = 1; }
  if (rd != duty)   { printf("FAIL: DUTY readback %u != %u\n", rd, duty);     fail = 1; }
  if (rc != EN)     { printf("FAIL: CTRL readback %u != %u\n", rc, EN);       fail = 1; }

  // ---- 2) COUNT 라이브니스 (카운터가 돌고 period 미만 유지) ----
  uint32_t mx = 0, prev = reg_read32(MOTOR_COUNT), moved = 0;
  for (int i = 0; i < 300; i++) {
    uint32_t c = reg_read32(MOTOR_COUNT);
    if (c >= period) { printf("FAIL: COUNT %u >= period %u\n", c, period); fail = 1; break; }
    if (c > mx)  mx = c;
    if (c != prev) moved = 1;
    prev = c;
  }
  if (!moved) { printf("FAIL: COUNT not advancing\n"); fail = 1; }
  printf("COUNT max seen=%u (period=%u)\n", mx, period);

  // ---- 3) 방향 토글 (VCD에서 in1/in2 스왑 확인용 자극) ----
  reg_write32(MOTOR_CTRL, EN | DIR);   // 역회전
  nops(500);
  reg_write32(MOTOR_CTRL, EN);         // 정회전 복귀
  nops(500);

  // ---- 4) 정지 (enable=0 → ena/in1/in2 모두 0) ----
  reg_write32(MOTOR_CTRL, 0);
  nops(300);

  printf(fail ? "MOTOR SIM: FAIL\n" : "MOTOR SIM: PASS\n");
  return fail;
}
