# VCU118에 모터 비트스트림을 JTAG로 프로그램 (휘발성 — 전원 끄면 사라짐, 브링업용)
# 실행:  vivado -mode batch -source fpga/program_motor.tcl
#   (GUI 크래시 회피용 배치 모드. vivado가 PATH에 있어야 함 = 빌드 때와 같은 셸)

set BIT /home/esca/chipyard/fpga/generated-src/chipyard.fpga.vcu118.VCU118FPGATestHarness.RocketMotorVCU118Config/obj/VCU118FPGATestHarness.bit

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

puts "=== Programmed: $BIT ==="
close_hw_manager
