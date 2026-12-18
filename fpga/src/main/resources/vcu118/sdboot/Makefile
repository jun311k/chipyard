# RISCV environment variable must be set
ROOT_DIR := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
BUILD_DIR := $(ROOT_DIR)/build

CC=$(RISCV)/bin/riscv64-unknown-elf-gcc
OBJCOPY=$(RISCV)/bin/riscv64-unknown-elf-objcopy
OBJDUMP=$(RISCV)/bin/riscv64-unknown-elf-objdump
CFLAGS=-march=rv64ima_zicsr_zifencei -mcmodel=medany -O2 -std=gnu11 -Wall -nostartfiles
CFLAGS+= -fno-common -g -DENTROPY=0 -mabi=lp64 -DNONSMP_HART=0
CFLAGS+= -I $(ROOT_DIR)/include -I.
LFLAGS=-static -nostdlib -L $(ROOT_DIR)/linker -T sdboot.elf.lds

# default to 1MHz but really should be overridden
PBUS_CLK ?= 1000000

# 부트롬이 섹터34부터 무조건 복사하는 바이트 수. 400kHz SPI 기준 1MiB ≈ 21초.
#   리눅스 이미지(~28MiB) → 30MiB(기본값) 필요
#   베어메탈(수십 KB)     → 1MiB(1048576) 로 줄이면 부팅 10분 → ~20초
PAYLOAD_SIZE_B ?= 31457280

# 빌드 플래그를 스탬프 파일에 기록해 elf 가 의존하게 한다.
# 소스를 안 건드리고 PBUS_CLK/PAYLOAD_SIZE_B 만 바꾸면 make 가 재빌드를 안 해서
# stale 한 sdboot.bin 이 그대로 비트스트림에 구워지던 문제를 막는다.
FLAGS_SIG := PBUS_CLK=$(PBUS_CLK) PAYLOAD_SIZE_B=$(PAYLOAD_SIZE_B)
stamp := $(BUILD_DIR)/.flags

.PHONY: FORCE
FORCE:

$(stamp): FORCE
	@mkdir -p $(BUILD_DIR)
	@echo '$(FLAGS_SIG)' | cmp -s - $@ || echo '$(FLAGS_SIG)' > $@

default: elf bin dump

elf := $(BUILD_DIR)/sdboot.elf
$(elf): head.S kprintf.c sd.c $(stamp)
	mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -DTL_CLK="$(PBUS_CLK)UL" -DPAYLOAD_SIZE_B=$(PAYLOAD_SIZE_B) $(LFLAGS) -o $@ head.S sd.c kprintf.c

.PHONY: elf
elf: $(elf)

bin := $(BUILD_DIR)/sdboot.bin
$(bin): $(elf)
	mkdir -p $(BUILD_DIR)
	$(OBJCOPY) -O binary --change-addresses=-0x10000 $< $@

.PHONY: bin
bin: $(bin)

dump := $(BUILD_DIR)/sdboot.dump
$(dump): $(elf)
	$(OBJDUMP) -D -S $< > $@

.PHONY: dump
dump: $(dump)

.PHONY: clean
clean::
	rm -rf $(BUILD_DIR)
