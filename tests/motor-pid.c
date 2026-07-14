// VPU(VFPID) 폐루프 속도 제어 데모 — 모터 2채널 동시 (SaturnMotorRocketConfig)
//
// 루프 구조 (매 틱 = 16384 사이클):
//   ENCPOS 읽기 → vel = Δposition (counts/tick)   ← 센서 입력
//   actuator[m].currpoint = vel
//   VFPID 벡터 명령 1방 → 4 actuator PID 동시 계산 (2개 사용, dt=1틱)
//   u = actuator[m].output → 부호=방향(in1/in2), 크기=duty  ← 액추에이터 출력
//
// 플랜트: 하네스의 가짜 모터(WithSimMotorPlant).
//   DC 게인 ≈ 1 (duty 레지스터 값 ≈ 정상상태 counts/tick), 1차 지연 τ ≈ 0.5틱.
//
// 목표: ch0 = +400 counts/tick (정회전), ch1 = -300 counts/tick (역회전)
// 판정: 마지막 8틱 평균 |오차| ≤ |목표|의 10% + 20 → PASS

#include <stdio.h>
#include "mmio.h"

#define CH_BASE(c)      (0x4000L + (c) * 0x20L)
#define MOTOR_CTRL(c)   (CH_BASE(c) + 0x00)
#define MOTOR_DUTY(c)   (CH_BASE(c) + 0x04)
#define MOTOR_PERIOD(c) (CH_BASE(c) + 0x08)
#define MOTOR_ENC(c)    (CH_BASE(c) + 0x10)

#define EN  (1u << 0)
#define DIR (1u << 1)

#define NM      2          // 제어할 모터 수
#define PERIOD  1024       // PWM 주기 = 플랜트 duty 측정 윈도우와 동일 → duty 1:1 매핑
#define TICK    16384ULL   // 제어 주기 (cycles) — 플랜트 게인 1의 기준
#define STEPS   40
#define AVG_N   8          // 마지막 몇 틱으로 수렴 판정할지

// VFPID 명령어의 actuator 레이아웃 = 벡터 레지스터 1개(e64 x8, VLEN=512)
typedef struct {
    double setpoint;
    double currpoint;
    double Kp, Ki, Kd;
    double I_prev;
    double error_prev;
    double output;
} Actuator;

static inline uint64_t rdcycle(void) {
    uint64_t c; asm volatile("csrr %0, cycle" : "=r"(c)); return c;
}

// vfpid_4d.c와 동일한 시퀀스: v1~v4에 4 actuator 로드 → 커스텀 명령 1방 → 저장
static void vfpid4(Actuator *a, const double *dt) {
    asm volatile(
        "vsetivli t0, 8, e64, m1, ta, ma\n\t"
        "fld fa0, (%1)\n\t"
        "vle64.v v1, (%0)\n\t"
        "addi t1, %0, 64\n\t"
        "vle64.v v2, (t1)\n\t"
        "addi t2, t1, 64\n\t"
        "vle64.v v3, (t2)\n\t"
        "addi t3, t2, 64\n\t"
        "vle64.v v4, (t3)\n\t"
        ".word 0b00001110000101010101001001010111\n\t"   // vfpid64b.vf
        "vse64.v v1, (%0)\n\t"
        "vse64.v v2, (t1)\n\t"
        "vse64.v v3, (t2)\n\t"
        "vse64.v v4, (t3)\n\t"
        :
        : "r"(a), "r"(dt)
        : "t0", "t1", "t2", "t3", "fa0", "v1", "v2", "v3", "v4", "memory");
}

int main(void)
{
    // I_prev/error_prev는 VFPID 명령어가 매 틱 자동 갱신(레지스터→메모리 왕복)
    //                 sp      cp   Kp    Ki    Kd    I    e_prev out
    Actuator act[4] = {
        { 400.0, 0.0, 0.40, 0.25, 0.02, 0.0, 0.0, 0.0 },   // motor 0: +400
        {-300.0, 0.0, 0.40, 0.25, 0.02, 0.0, 0.0, 0.0 },   // motor 1: -300 (역방향)
        { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },        // 미사용
        { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }         // 미사용
    };
    double dt = 1.0;   // 시간 단위 = 1틱 → Ki/Kd도 틱 기준으로 튜닝

    // PWM/엔코더 초기화 (duty=0, 정지 상태에서 시작)
    for (int m = 0; m < NM; m++) {
        reg_write32(MOTOR_PERIOD(m), PERIOD);
        reg_write32(MOTOR_DUTY(m),   0);
        reg_write32(MOTOR_CTRL(m),   EN);
        reg_write32(MOTOR_ENC(m),    0);
    }

    int32_t prev[NM] = {0, 0};
    int32_t err_acc[NM] = {0, 0};

    // 주의: HTIF printf가 매우 느려서(수 틱 분량) 고정 next += TICK 방식은 스케줄이
    // 밀려 측정 윈도우가 뭉개진다 → 실제 경과 사이클을 재서
    //   (1) 속도를 counts/tick으로 정규화, (2) 실측 dt(틱 단위)를 VFPID에 전달.
    // VFPID가 I += e*dt, D = Δe/dt로 스케일하므로 지터가 수학적으로 보정된다.
    uint64_t last = rdcycle();
    uint64_t next = last + TICK;
    for (int t = 0; t < STEPS; t++) {
        while (rdcycle() < next) { }   // 최소 1틱 경과 보장
        uint64_t now = rdcycle();
        double dtick = (double)(now - last) / (double)TICK;   // 실제 경과 (틱)
        last = now;
        next = now + TICK;             // '지금' 기준으로 재동기화 (밀림 누적 방지)

        // ---- 센서 → PID 입력 (counts/tick으로 정규화) ----
        int32_t vel[NM];
        for (int m = 0; m < NM; m++) {
            int32_t pos = (int32_t)reg_read32(MOTOR_ENC(m));
            double v = (double)(pos - prev[m]) / dtick;
            prev[m] = pos;
            vel[m] = (int32_t)v;
            act[m].currpoint = v;
        }

        // ---- VPU: PID 4개 동시 계산 (VFPID 벡터 명령 1방, dt=실측) ----
        dt = dtick;
        vfpid4(act, &dt);

        // ---- PID 출력 → 액추에이터 (부호=방향, 크기=duty) ----
        int32_t duty[NM];
        for (int m = 0; m < NM; m++) {
            double u = act[m].output;
            int32_t d = (u < 0) ? (int32_t)(-u) : (int32_t)u;
            if (d > PERIOD) d = PERIOD;   // 포화
            duty[m] = d;
            reg_write32(MOTOR_DUTY(m), (uint32_t)d);
            reg_write32(MOTOR_CTRL(m), EN | ((u < 0) ? DIR : 0));
        }

        if ((t & 3) == 0)
            printf("t=%2d  ch0 vel=%4d duty=%4d | ch1 vel=%4d duty=%4d\n",
                   t, vel[0], duty[0], vel[1], duty[1]);

        // 마지막 AVG_N틱 오차 누적 (수렴 판정용)
        if (t >= STEPS - AVG_N) {
            for (int m = 0; m < NM; m++) {
                int32_t e = (int32_t)act[m].setpoint - vel[m];
                err_acc[m] += (e < 0) ? -e : e;
            }
        }
    }

    // ---- 수렴 판정 ----
    int fail = 0;
    for (int m = 0; m < NM; m++) {
        int32_t sp  = (int32_t)act[m].setpoint;
        int32_t avg = err_acc[m] / AVG_N;
        int32_t tol = ((sp < 0 ? -sp : sp) / 10) + 20;
        printf("ch%d: setpoint=%d avg|err|=%d tol=%d %s\n",
               m, sp, avg, tol, (avg <= tol) ? "ok" : "FAIL");
        if (avg > tol) fail = 1;
    }

    printf(fail ? "MOTOR PID: FAIL\n" : "MOTOR PID: PASS\n");
    return fail;
}
