# VCU118에 비트스트림을 JTAG로 프로그램 (휘발성 — 전원 끄면 사라짐, 브링업용)
#
#   vivado -mode batch -source fpga/program_motor.tcl
#   vivado -mode batch -source fpga/program_motor.tcl -tclargs RocketMotorVCU118Config
#
# (GUI 크래시 회피용 배치 모드. vivado 가 PATH 에 있어야 함 = 빌드 때와 같은 셸)

# 기본값 = 2026-08-12 베어메탈 2채널. 인자로 다른 config 를 줄 수 있다.
set CONFIG RocketMotorBaremetalVCU118Config
if {$argc >= 1} { set CONFIG [lindex $argv 0] }

set FPGA_DIR [file dirname [file normalize [info script]]]
set BIT $FPGA_DIR/generated-src/chipyard.fpga.vcu118.VCU118FPGATestHarness.$CONFIG/obj/VCU118FPGATestHarness.bit

if {![file exists $BIT]} {
    puts "ERROR: 비트스트림이 없다 — $BIT"
    puts "  빌드부터:  make -C fpga SUB_PROJECT=vcu118 CONFIG=$CONFIG bitstream"
    exit 1
}

# 굽은 시각을 찍는다. 예전에 stale 산출물을 올려서 헤맨 적이 있어서(26-07-03),
# 방금 만든 게 맞는지 눈으로 확인하고 넘어간다.
puts "=== config : $CONFIG"
puts "=== bit    : $BIT"
puts "=== built  : [clock format [file mtime $BIT] -format {%Y-%m-%d %H:%M:%S}]"

open_hw_manager
connect_hw_server
open_hw_target

# JTAG 체인에서 Xilinx FPGA(xcvu9p) 선택 (VCU118엔 system controller도 있어 glob으로 고름)
set dev [lindex [get_hw_devices xcvu9p*] 0]
current_hw_device $dev
refresh_hw_device -update_hw_probes false $dev

set_property PROGRAM.FILE $BIT $dev
program_hw_devices $dev
refresh_hw_device $dev

puts "=== Programmed: $CONFIG ==="
close_hw_manager
