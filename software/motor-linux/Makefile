CROSS_COMPILE ?= riscv64-unknown-linux-gnu-
CC := $(CROSS_COMPILE)gcc
OBJDUMP := $(CROSS_COMPILE)objdump

CFLAGS := -O2 -g -Wall -Wextra -std=gnu11
CFLAGS += -march=rv64imafdv_zicsr_zifencei -mabi=lp64d
LDFLAGS := -static

.PHONY: all clean dump
all: motorctl motorctl.dump

motorctl: motor.c
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $<

# Keep source, symbols, and instruction addresses together for timing analysis.
motorctl.dump: motorctl
	$(OBJDUMP) -d -S -l -C -M no-aliases,numeric $< > $@

dump: motorctl.dump

clean:
	rm -f motorctl motorctl.dump
