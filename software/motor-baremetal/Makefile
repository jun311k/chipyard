# 베어메탈 모터 모니터
#
#   빌드:  cd ~/chipyard && source env.sh && make -C software/motor-baremetal
#   산출:  build/monitor.bin  ← SD 섹터34에 dd 할 flat payload
#
# 부트롬(sdboot)이 섹터34부터 PAYLOAD_SIZE_B 만큼 0x80000000 으로 복사하고 점프한다.
# 대상 config 는 RocketMotorBaremetalVCU118Config (payload 1MiB → 부팅 ~20초).

ROOT_DIR  := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
BUILD_DIR := $(ROOT_DIR)build
SDBOOT    := $(ROOT_DIR)../../fpga/src/main/resources/vcu118/sdboot

# RISCV 가 있으면 그 툴체인, 없으면 PATH 에서 찾는다
CROSS   := $(if $(RISCV),$(RISCV)/bin/,)riscv64-unknown-elf-
CC      := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
OBJDUMP := $(CROSS)objdump
SIZE    := $(CROSS)size

# WithFPGAFreq75MHz 기준. config 주파수를 바꾸면 같이 맞출 것.
# 틀려도 지연 길이(스윕 간격)만 어긋날 뿐 동작은 깨지지 않는다.
CPU_HZ ?= 75000000

# 어떤 main 을 빌드할지. 산출물 이름도 여기 따라간다.
#   make                 -> monitor (브링업/계측용, 명령 많음)
#   make MAIN=simple     -> simple  (모터 구동만, 명령 6개)
#   make MAIN=vec CPU_HZ=50000000
#                        -> vec    (scalar/RVV/VFPID 실측, Saturn 50MHz 구성 전용)
MAIN ?= monitor

# FPU 사용 (head.S 에서 mstatus.FS 를 켠다). PID 가 float 연산이라
# 소프트플로트로 재면 사이클 수가 대표성이 없다. 코어는 rv64imafdc.
# MAIN=vec 는 RVV/VFPID 를 쓰므로 march 에 v 를 더한다 (head.S 가 mstatus.VS 도 켠다).
MARCH ?= rv64imafd_zicsr_zifencei
ifeq ($(MAIN),vec)
MARCH := rv64imafdv_zicsr_zifencei
endif
CFLAGS  = -march=$(MARCH) -mabi=lp64d -mcmodel=medany
CFLAGS += -O2 -std=gnu11 -Wall -Wextra -g
CFLAGS += -ffreestanding -fno-common -nostartfiles
CFLAGS += -I $(SDBOOT)/include -I $(ROOT_DIR)   # platform.h (메모리맵) 재사용
CFLAGS += -DCPU_HZ=$(CPU_HZ)UL
LFLAGS  = -static -nostdlib -T $(ROOT_DIR)monitor.lds

SRCS := head.S $(MAIN).c uart.c

elf  := $(BUILD_DIR)/$(MAIN).elf
bin  := $(BUILD_DIR)/$(MAIN).bin
dump := $(BUILD_DIR)/$(MAIN).dump

.PHONY: default
default: $(bin) $(dump)
	@$(SIZE) $(elf)
	@echo "payload: $(bin) ($$(stat -c %s $(bin)) B)"

$(elf): $(SRCS) monitor.lds uart.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) $(LFLAGS) -o $@ $(SRCS)

$(bin): $(elf)
	$(OBJCOPY) -O binary $< $@

$(dump): $(elf)
	$(OBJDUMP) -D -S $< > $@

# 호스트에서 파서/포맷터/명령처리 검사 (RISCV 툴체인 불필요).
# SD 굽기 사이클이 회당 ~2.5분이라 로직 버그는 여기서 잡고 넘어간다.
.PHONY: test
test:
	@$(MAKE) --no-print-directory -C $(ROOT_DIR)test run

.PHONY: clean
clean:
	rm -rf $(BUILD_DIR)
	@$(MAKE) --no-print-directory -C $(ROOT_DIR)test clean
