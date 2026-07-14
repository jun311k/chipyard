package chipyard.fpga.vcu118

import chisel3._
import chisel3.experimental.{BaseModule}

import org.chipsalliance.diplomacy.nodes.{HeterogeneousBag}
import freechips.rocketchip.tilelink.{TLBundle}

import sifive.blocks.devices.uart.{UARTPortIO}
import sifive.blocks.devices.spi.{HasPeripherySPI, SPIPortIO}

import chipyard._
import chipyard.harness._
import chipyard.iobinders._

/*** UART ***/
class WithUART extends HarnessBinder({
  case (th: VCU118FPGATestHarnessImp, port: UARTPort, chipId: Int) => {
    th.vcu118Outer.io_uart_bb.bundle <> port.io
  }
})

/*** SPI ***/
class WithSPISDCard extends HarnessBinder({
  case (th: VCU118FPGATestHarnessImp, port: SPIPort, chipId: Int) => {
    th.vcu118Outer.io_spi_bb.bundle <> port.io
  }
})

/*** Experimental DDR ***/
class WithDDRMem extends HarnessBinder({
  case (th: VCU118FPGATestHarnessImp, port: TLMemPort, chipId: Int) => {
    val bundles = th.vcu118Outer.ddrClient.out.map(_._1)
    val ddrClientBundle = Wire(new HeterogeneousBag(bundles.map(_.cloneType)))
    bundles.zip(ddrClientBundle).foreach { case (bundle, io) => bundle <> io }
    ddrClientBundle <> port.io
  }
})

class WithJTAG extends HarnessBinder({
  case (th: VCU118FPGATestHarnessImp, port: JTAGPort, chipId: Int) => {
    val jtag_io = th.vcu118Outer.jtagPlacedOverlay.overlayOutput.jtag.getWrappedValue
    port.io.TCK := jtag_io.TCK
    port.io.TMS := jtag_io.TMS
    port.io.TDI := jtag_io.TDI
    jtag_io.TDO.data := port.io.TDO
    jtag_io.TDO.driven := true.B
    // ignore srst_n
    jtag_io.srst_n := DontCare

  }
})

class WithMotorHarness extends HarnessBinder({
  case (th: VCU118FPGATestHarnessImp, port: MotorPort, chipId: Int) => {
    // 1) FPGA 최상위에 출력 핀 3개 생성
    val ena = IO(Output(Bool())).suggestName("motor_ena")
    val in1 = IO(Output(Bool())).suggestName("motor_in1")
    val in2 = IO(Output(Bool())).suggestName("motor_in2")

    // 2) 토큰의 신호를 그 핀에 연결
    ena := port.io.ena
    in1 := port.io.in1
    in2 := port.io.in2

    // 3) 각 핀을 실제 패키지 핀 + IOSTANDARD에 constraint
    th.vcu118Outer.xdc.addPackagePin(ena, "N28")
    th.vcu118Outer.xdc.addIOStandard(ena, "LVCMOS12")
    th.vcu118Outer.xdc.addPackagePin(in1, "M30")
    th.vcu118Outer.xdc.addIOStandard(in1, "LVCMOS12")
    th.vcu118Outer.xdc.addPackagePin(in2, "N30")
    th.vcu118Outer.xdc.addIOStandard(in2, "LVCMOS12")
  }
})
