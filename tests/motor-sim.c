// L298N 모터 MMIO peripheral **시뮬용** 베어메탈 테스트 (MotorRocketConfig / SaturnMotorRocketConfig)
//
// tests/motor.c 는 무한루프(while(1))라 시뮬에서 종료 안 됨 → 이 파일은 종료·자가검증 버전.
// AbstractConfig 기반 config라 HTIF printf/tohost 종료가 동작한다.
//
// 2채널 + 엔코더 버전. 채널 c의 base = 0x4000 + c*0x20.
//   base+0x00 CTRL   (bit0=en, bit1=dir)
//   base+0x04 DUTY
//   base+0x08 PERIOD
//   base+0x0C COUNT  (RO, PWM 카운터)
//   base+0x10 ENCPOS (RW, 쿼드러처 position — 쓰면 그 값으로 설정 = 홈잉/제로화)
//
// 검증 내용 (채널마다):
//   1) MMIO 라이트백  : PERIOD/DUTY/CTRL 재독 (주소 디코드 + regmap + 채널 stride 검증)
//   2) COUNT 라이브니스: PWM 카운터가 돌고 period 미만으로 wrap
//   3) 엔코더 RW      : ENCPOS에 쓴 값이 반영 (프리셋), 0 쓰면 제로화
//   4) 엔코더 디코더  : 하네스의 가짜 쿼드러처 자극(up 방향)으로 position 증가
//   5) 방향/정지 토글 : VCD에서 in1/in2 스왑, enable=0 시 출력 0 확인용 자극
//
// PWM 실제 duty(=ena high 비율)는 소프트웨어로 못 읽음(출력핀) → VCD 파형으로 확인.

#include <stdio.h>
#include "mmio.h"

#define NCH          2
#define CH_BASE(c)   (0x4000L + (c) * 0x20L)
#define MOTOR_CTRL(c)   (CH_BASE(c) + 0x00)
#define MOTOR_DUTY(c)   (CH_BASE(c) + 0x04)
#define MOTOR_PERIOD(c) (CH_BASE(c) + 0x08)
#define MOTOR_COUNT(c)  (CH_BASE(c) + 0x0C)
#define MOTOR_ENC(c)    (CH_BASE(c) + 0x10)

#define EN  (1u << 0)   // enable
#define DIR (1u << 1)   // direction (0=정회전, 1=역회전)

static void nops(volatile int n) { while (n--) asm volatile("nop"); }

int main(void)
{
  int fail = 0;

  for (int c = 0; c < NCH; c++) {
    printf("--- channel %d (base=0x%lx) ---\n", c, CH_BASE(c));
    uint32_t period = 20, duty = 5;   // 25% duty, 짧은 주기 → VCD에 PWM 주기 많이 캡처

    reg_write32(MOTOR_PERIOD(c), period);
    reg_write32(MOTOR_DUTY(c),   duty);
    reg_write32(MOTOR_CTRL(c),   EN);    // enable, 정회전

    // ---- 1) MMIO 라이트백 검증 (주소 디코드 + regmap + stride) ----
    uint32_t rp = reg_read32(MOTOR_PERIOD(c));
    uint32_t rd = reg_read32(MOTOR_DUTY(c));
    uint32_t rc = reg_read32(MOTOR_CTRL(c)) & 0x3;
    printf("ch%d readback: PERIOD=%u DUTY=%u CTRL=%u\n", c, rp, rd, rc);
    if (rp != period) { printf("FAIL: ch%d PERIOD readback %u != %u\n", c, rp, period); fail = 1; }
    if (rd != duty)   { printf("FAIL: ch%d DUTY readback %u != %u\n", c, rd, duty);     fail = 1; }
    if (rc != EN)     { printf("FAIL: ch%d CTRL readback %u != %u\n", c, rc, EN);       fail = 1; }

    // ---- 2) COUNT 라이브니스 (카운터가 돌고 period 미만 유지) ----
    uint32_t mx = 0, prev = reg_read32(MOTOR_COUNT(c)), moved = 0;
    for (int i = 0; i < 300; i++) {
      uint32_t v = reg_read32(MOTOR_COUNT(c));
      if (v >= period) { printf("FAIL: ch%d COUNT %u >= period %u\n", c, v, period); fail = 1; break; }
      if (v > mx)   mx = v;
      if (v != prev) moved = 1;
      prev = v;
    }
    if (!moved) { printf("FAIL: ch%d COUNT not advancing\n", c); fail = 1; }
    printf("ch%d COUNT max seen=%u (period=%u)\n", c, mx, period);

    // ---- 3) 엔코더 프리셋/제로화 (RW 검증) ----
    // 하네스 자극이 계속 카운트하므로 쓰기 직후 읽어도 몇 카운트 흘러있을 수 있다 → 여유 범위로 판정
    reg_write32(MOTOR_ENC(c), 1000000);
    uint32_t pre = reg_read32(MOTOR_ENC(c));
    if (pre < 1000000 || pre > 1000000 + 1000) {
      printf("FAIL: ch%d ENC preset readback %u (expected ~1000000)\n", c, pre); fail = 1;
    }
    reg_write32(MOTOR_ENC(c), 0);        // 제로화 (홈잉)
    uint32_t p0 = reg_read32(MOTOR_ENC(c));
    if (p0 > 1000) { printf("FAIL: ch%d ENC zero readback %u (expected ~0)\n", c, p0); fail = 1; }

    // ---- 4) 엔코더 디코더 라이브니스 (하네스 자극 = up 방향 → 증가해야) ----
    nops(3000);
    uint32_t p1 = reg_read32(MOTOR_ENC(c));
    int32_t delta = (int32_t)(p1 - p0);
    printf("ch%d ENC p0=%u p1=%u delta=%d\n", c, p0, p1, delta);
    if (delta <= 0) { printf("FAIL: ch%d ENC not counting up (delta=%d)\n", c, delta); fail = 1; }

    // ---- 5) 방향 토글 + 정지 (VCD 확인용 자극) ----
    reg_write32(MOTOR_CTRL(c), EN | DIR);   // 역회전
    nops(500);
    reg_write32(MOTOR_CTRL(c), EN);         // 정회전 복귀
    nops(500);
    reg_write32(MOTOR_CTRL(c), 0);          // 정지 (ena/in1/in2 모두 0)
    nops(300);
  }

  printf(fail ? "MOTOR SIM: FAIL\n" : "MOTOR SIM: PASS\n");
  return fail;
}
