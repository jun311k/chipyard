// 호스트 테스트용 uart.h 대체.
//
// 컴파일 시 -D_MOTOR_UART_H 로 진짜 uart.h 의 인클루드 가드를 미리 켜 두고
// -include 로 이 파일을 끼워 넣는다. 그러면 uart.c/monitor.c 의 #include "uart.h"
// 는 아무것도 하지 않고, 대신 여기 선언이 쓰인다.
//
// kputc 만 테스트가 가로챈다 (출력을 버퍼에 모으기 위해). kputs/kprintf 는
// 진짜 uart.c 를 그대로 컴파일해 검사한다 — 그게 이번에 새로 쓴 코드다.

#ifndef _FAKE_UART_H
#define _FAKE_UART_H

#include <stdint.h>

void kputc(char c);                  // 테스트가 구현 (출력 캡처)
int  kgetc_nb(void);                 // 테스트가 구현 (항상 -1 = 키 없음)
void kputs(const char *s);           // 진짜 uart.c
void kprintf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

static inline void uart_init(void) { }
static inline int kgetc(void) { return -1; }

#endif
