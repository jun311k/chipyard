# 호스트에서 모니터 로직을 검사한다 (RISCV 툴체인 불필요).
#
#   make -C software/motor-baremetal/test run
#
# 진짜 uart.c / monitor.c 를 그대로 컴파일한다. 복사본이 아니라서 어긋날 수가 없다.
#   -D_MOTOR_UART_H : 진짜 uart.h 의 인클루드 가드를 미리 켜서 본문을 건너뛴다
#                     (platform.h 와 MMIO 주소가 호스트엔 없으므로)
#   -include fake_uart.h : 대신 이 선언들을 쓴다. kputc 만 테스트가 가로챈다
#   -DMOTOR_BASE  : MMIO 를 가짜 배열로 돌린다

ROOT_DIR  := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
BUILD_DIR := $(ROOT_DIR)build
SRC_DIR   := $(ROOT_DIR)..

CFLAGS  = -std=gnu11 -O1 -g -Wall -Wextra
CFLAGS += -D_MOTOR_UART_H -include $(ROOT_DIR)fake_uart.h
CFLAGS += -DMOTOR_BASE="((unsigned long)fake_motor)"
CFLAGS += -DCPU_HZ=75000000UL
CFLAGS += -I $(ROOT_DIR) -I $(SRC_DIR)

bin := $(BUILD_DIR)/test_monitor

.PHONY: default
default: $(bin)

# monitor.c 는 test_monitor.c 가 #include 하므로 여기 나열하지 않는다
$(bin): test_monitor.c $(SRC_DIR)/monitor.c $(SRC_DIR)/uart.c $(ROOT_DIR)fake_uart.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ test_monitor.c $(SRC_DIR)/uart.c

.PHONY: run
run: $(bin)
	@$(bin)

.PHONY: clean
clean:
	rm -rf $(BUILD_DIR)
