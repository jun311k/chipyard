/* 베어메탈 모니터 링커 스크립트.
 *
 * 부트롬이 payload 를 0x80000000 에 그대로 복사하고 그리로 점프하므로,
 * 이미지는 0x80000000 에서 시작하고 첫 바이트가 _start 여야 한다.
 * → .text.init 을 .text 맨 앞에 KEEP.
 *
 * objcopy -O binary 는 가장 낮은 LOAD 섹션부터 뽑으므로 결과 .bin 이 곧 payload 다.
 * .bss 는 NOLOAD 라 파일에 안 들어간다 (head.S 가 런타임에 0 으로 채운다).
 */

OUTPUT_ARCH("riscv")
ENTRY(_start)

SECTIONS
{
	. = 0x80000000;

	.text : {
		KEEP(*(.text.init))
		*(.text .text.*)
	}

	.rodata : ALIGN(8) {
		*(.rodata .rodata.*)
		*(.srodata .srodata.*)
	}

	.data : ALIGN(8) {
		*(.data .data.*)
	}

	.sdata : ALIGN(8) {
		PROVIDE(__global_pointer$ = . + 0x800);
		*(.sdata .sdata.*)
	}

	.bss (NOLOAD) : ALIGN(8) {
		PROVIDE(_fbss = .);
		*(.sbss .sbss.*)
		*(.bss .bss.*)
		*(COMMON)
		. = ALIGN(8);
		PROVIDE(_ebss = .);
	}

	/* 스택. DRAM 은 넉넉하니 여유있게 잡는다 */
	. = ALIGN(16);
	. += 64K;
	PROVIDE(_sp = .);

	/DISCARD/ : {
		*(.eh_frame .eh_frame.*)
		*(.comment)
		*(.note .note.*)
	}
}
