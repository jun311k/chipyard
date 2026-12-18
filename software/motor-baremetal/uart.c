// 최소 printf. %d %u %x %s %c %% + 폭 지정(%7u, %04x) + l 수식자.
// 부동소수점/부호폭/정밀도는 지원하지 않는다 (모니터에 필요 없음).

#include <stdarg.h>
#include <stdint.h>

#include "uart.h"

void kputs(const char *s)
{
	while (*s)
		kputc(*s++);
}

// v 를 base 진수로, 최소 width 자리까지 pad 로 채워 출력. neg 면 '-' 를 붙인다.
// 자릿수를 역순 버퍼에 쌓고 뒤집어 내보내므로, 버퍼 뒤쪽에 넣은 것이 앞에 나온다.
//
// 부호와 패딩의 순서가 pad 종류에 따라 다르다 (C 표준과 동일):
//   "%4d",  -5  ->  "  -5"   공백 패딩은 부호 바깥쪽
//   "%04d", -5  ->  "-005"   0 패딩은 부호 안쪽
static void putnum(unsigned long v, unsigned base, int width, char pad, int neg)
{
	char tmp[24];
	int n = 0;

	if (v == 0)
		tmp[n++] = '0';
	while (v) {
		unsigned d = (unsigned)(v % base);
		tmp[n++] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
		v /= base;
	}

	if (neg && pad == '0') {
		while (n < width - 1 && n < (int)sizeof(tmp) - 1)
			tmp[n++] = '0';
		tmp[n++] = '-';
	} else {
		if (neg && n < (int)sizeof(tmp))
			tmp[n++] = '-';
		while (n < width && n < (int)sizeof(tmp))
			tmp[n++] = pad;
	}

	while (n)
		kputc(tmp[--n]);
}

void kprintf(const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);

	while (*fmt) {
		char pad = ' ';
		int width = 0, is_long = 0, left = 0;

		if (*fmt != '%') {
			kputc(*fmt++);
			continue;
		}
		fmt++;

		// '-' 는 %s 에서만 의미가 있다 (표 컬럼 정렬용). 숫자는 항상 오른쪽 정렬.
		if (*fmt == '-') { left = 1; fmt++; }
		if (*fmt == '0') { pad = '0'; fmt++; }
		while (*fmt >= '0' && *fmt <= '9') { width = width * 10 + (*fmt - '0'); fmt++; }
		while (*fmt == 'l') { is_long = 1; fmt++; }

		switch (*fmt) {
		case 'd': {
			long v = is_long ? va_arg(ap, long) : (long)va_arg(ap, int);
			// -(unsigned long)v 로 뒤집으면 LONG_MIN 도 안전하다
			// (-v 는 오버플로 UB)
			if (v < 0)
				putnum(-(unsigned long)v, 10, width, pad, 1);
			else
				putnum((unsigned long)v, 10, width, pad, 0);
			break;
		}
		case 'u':
			putnum(is_long ? va_arg(ap, unsigned long) : va_arg(ap, unsigned int),
			       10, width, pad, 0);
			break;
		case 'x':
			putnum(is_long ? va_arg(ap, unsigned long) : va_arg(ap, unsigned int),
			       16, width, pad, 0);
			break;
		case 's': {
			const char *s = va_arg(ap, const char *);
			int n = 0;

			if (!s)
				s = "(null)";
			while (s[n])
				n++;
			if (!left)
				while (n < width--)
					kputc(' ');
			kputs(s);
			if (left)
				while (n++ < width)
					kputc(' ');
			break;
		}
		case 'c':
			kputc((char)va_arg(ap, int));
			break;
		case '%':
			kputc('%');
			break;
		default:
			kputc('%');
			if (*fmt)
				kputc(*fmt);
			break;
		}
		if (*fmt)
			fmt++;
	}

	va_end(ap);
}
