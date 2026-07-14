// L298N 모터 MMIO peripheral 베어메탈 테스트 (RocketMotorVCU118Config)
//
// 레지스터 맵 (물리 주소, base=0x4000):
//   0x4000 CTRL   bit0=enable, bit1=direction
//   0x4004 DUTY   PWM high 클럭수
//   0x4008 PERIOD PWM 주기 클럭수 (PWM주파수 = pbusClk / period, 75MHz면 period=5000 → 15kHz)
//   0x400C COUNT  살아있는 카운터 (읽기전용)
//
// 주의: 이 config는 SerialTLKey=Nil이라 HTIF printf 출력 없음.
//   → 결과는 모터 회전 / 로직애널라이저로 확인. (printf 안 씀)
//   실행: OpenOCD+GDB로  (gdb) load motor.riscv ; continue

#include "mmio.h"

#define MOTOR_BASE   0x4000L
#define MOTOR_CTRL   (MOTOR_BASE + 0x00)
#define MOTOR_DUTY   (MOTOR_BASE + 0x04)
#define MOTOR_PERIOD (MOTOR_BASE + 0x08)
#define MOTOR_COUNT  (MOTOR_BASE + 0x0C)

#define EN  (1u << 0)   // enable
#define DIR (1u << 1)   // direction (0=정회전, 1=역회전)

static void delay(volatile unsigned n) { while (n--) asm volatile("nop"); }

int main(void)
{
  // PWM 설정
  reg_write32(MOTOR_PERIOD, 5000);   // 15kHz @ 75MHz
  reg_write32(MOTOR_DUTY,   2500);   // 50%
  reg_write32(MOTOR_CTRL,   EN);     // enable, 정회전

  // 데모 루프: 속도 스윕 + 방향 토글 (원치 않으면 위 3줄만 두고 while(1); 로)
  while (1) {
    // 속도 up
    for (unsigned d = 1000; d <= 4500; d += 500) {
      reg_write32(MOTOR_DUTY, d);
      delay(3000000);
    }
    // 역회전
    reg_write32(MOTOR_CTRL, EN | DIR);
    delay(6000000);
    // 정회전 복귀
    reg_write32(MOTOR_CTRL, EN);
  }
  return 0;
}
