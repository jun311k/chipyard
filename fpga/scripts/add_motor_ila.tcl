# Insert an ILA after synthesis for the two motor DUTY register write events.
# DontTouch in MotorControl.scala preserves the strobes as separate nets after
# FIRRTL lowers the Vec; use the 50 MHz system clock that clocks the motor
# peripheral's DUTY registers.

set ila_clock [get_nets -quiet -of_objects \
  [get_pins -quiet harnessSysPLL/inst/mmcme4_adv_inst/CLKOUT0]]
set ila_write [lsort [get_nets -hier -quiet *ila_duty_write*]]
if {[llength $ila_clock] != 1} {
  error "expected one 50 MHz motor clock net, found [llength $ila_clock]: $ila_clock"
}
if {[llength $ila_write] != 2} {
  error "expected two motor DUTY-write nets, found [llength $ila_write]: $ila_write"
}

create_debug_core motor_duty_ila ila
set_property C_DATA_DEPTH 4096 [get_debug_cores motor_duty_ila]
set_property C_INPUT_PIPE_STAGES 0 [get_debug_cores motor_duty_ila]
set_property C_EN_STRG_QUAL false [get_debug_cores motor_duty_ila]

connect_debug_port motor_duty_ila/clk $ila_clock
set_property port_width 2 [get_debug_ports motor_duty_ila/probe0]
connect_debug_port motor_duty_ila/probe0 $ila_write
