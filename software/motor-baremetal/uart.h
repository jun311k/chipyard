// SiFive UART0 직접 제어 (베어메탈용).
//
// 이 config 는 SerialTLKey=Nil 이라 HTIF 가 없다. libgloss 의 htif_nano printf 는
// tohost 에 쓰고 fromhost 를 폴링하므로 여기서 쓰면 그냥 멈춘다. → UART 로 직접 나간다.
//
// kputc/kgetc 는 부트롬(fpga/src/main/resources/vcu118/sdboot/kprintf.h)의 검증된 구현.
// 포맷터(kprintf)만 새로 썼다 — 부트롬 것은 %x/%s/%c 만 지원해서 %d 가 없다.

#ifndef _MOTOR_UART_H
#define _MOTOR_UART_H

#include <stdint.h>
#include <platform.h>   // UART_CTRL_ADDR, UART_REG_*, UART_TXEN/RXEN (sdboot/include)

#define UREG32(p, i) ((p)[(i) >> 2])

static volatile uint32_t *const uart_regs = (void *)(UART_CTRL_ADDR);

// TX FIFO 가 가득 차면 bit31=1 → amoor 결과가 음수. 빌 때까지 재시도.
static inline void kputc(char c)
{
	volatile uint32_t *tx = &UREG32(uart_regs, UART_REG_TXFIFO);
#ifdef __riscv_atomic
	int32_t r;
	do {
		__asm__ __volatile__ (
			"amoor.w %0, %2, %1\n"
			: "=r" (r), "+A" (*tx)
			: "r" (c));
	} while (r < 0);
#else
	while ((int32_t)(*tx) < 0);
	*tx = c;
#endif
}

// RX FIFO: bit31=1 이면 비어 있음. 읽는 행위가 pop 이므로 반드시 한 번만 읽는다.
// 비었으면 -1, 아니면 0..255.
static inline int kgetc_nb(void)
{
	int32_t v = (int32_t)UREG32(uart_regs, UART_REG_RXFIFO);
	return (v < 0) ? -1 : (int)(v & 0xff);
}

static inline int kgetc(void)
{
	int c;
	while ((c = kgetc_nb()) < 0)
		;
	return c;
}

static inline void uart_init(void)
{
	UREG32(uart_regs, UART_REG_TXCTRL) = UART_TXEN;
	UREG32(uart_regs, UART_REG_RXCTRL) = UART_RXEN;
	// UART_REG_DIV 는 건드리지 않는다. 리셋값이 config 주파수 기준 115200 으로
	// 맞춰져 있고(UART.scala:269  divinit = dtsFrequency / initBaudRate(115200)),
	// 부트롬도 그대로 쓴다. → 부트롬 메시지가 보이는 그 설정 그대로 이어진다.
}

void kputs(const char *s);
void kprintf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#endif /* _MOTOR_UART_H */
