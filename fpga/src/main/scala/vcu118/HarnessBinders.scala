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

/*** Motor (L298N) ***/
// PMOD J53. bank 47(VCCO=1.2V) → LVCMOS12.
// 커넥터 앞단의 레벨시프터 U42(NXP NVT2008PW)가 1.2V ↔ 3.3V 로 변환해 L298N 을 구동한다.
//
// 핀아웃 출처: UG1224 (v1.4) Table 3-30 "Pmod Connector J52, J53 Connections
// through Level Shifter U41, U42 to FPGA U1" (p.92). J53 은 2x6 헤더이고
// 신호 8개가 두 줄로 마주본다 (Figure 3-23):
//
//        J53.1  N28 ── PMOD1_0      J53.2  P29 ── PMOD1_4
//        J53.3  M30 ── PMOD1_1      J53.4  L31 ── PMOD1_5
//        J53.5  N30 ── PMOD1_2      J53.6  M31 ── PMOD1_6
//        J53.7  P30 ── PMOD1_3      J53.8  R29 ── PMOD1_7
//        J53.9/10 = GND             J53.11/12 = UTIL_3V3
//
// 채널당 4핀: in1, in2 (출력, PWM 포함) + encA, encB (엔코더 A/B 입력).
// ch0 = 윗줄(J53.1/3/5/7), ch1 = 아랫줄(J53.2/4/6/8) — 채널이 한 줄씩 대응되고
// GND 는 바로 옆 J53.9/10 이다.
//
// ENA/ENB 는 FPGA 로 안 나간다 (2026-09-03, 엔코더 도착). 8핀에 2모터×(구동+엔코더)를
// 다 넣으려고 L298N 모듈의 ENA/ENB 점퍼를 5V 에 고정하고 PWM 을 in1/in2 에 싣는다
// (MotorControl.scala). in1 핀은 예전 ena 자리(J53.1 / J53.2)라 로직 애널라이저
// 프로브 위치는 그대로다.
//
// 엔코더: NVT2008 은 양방향 패스게이트라 입력도 통과한다. 엔코더 전원은 J53.11/12 의
// UTIL_3V3 에서 (5V 금지 — 레벨시프터 3.3V 측 상한). 출력이 오픈컬렉터면 3.3V 로 외부 풀업.
object MotorJ53Pins {
  // 순서: in1, in2, encA, encB
  val perChannel: Seq[Seq[String]] = Seq(
    Seq("N28", "M30", "N30", "P30"),  // ch0: J53.1 / .3 / .5 / .7 (윗줄)
    Seq("P29", "L31", "M31", "R29"))  // ch1: J53.2 / .4 / .6 / .8 (아랫줄)
}

class WithMotorHarness(loopbackExtraChannels: Boolean) extends HarnessBinder({
  case (th: VCU118FPGATestHarnessImp, port: MotorPort, chipId: Int) => {
    val nCh = port.io.ch.size
    val nPins = MotorJ53Pins.perChannel.size
    require(loopbackExtraChannels || nCh <= nPins,
      s"J53 에 배정된 핀은 ${MotorJ53Pins.perChannel.size}채널분인데 peripheral 은 ${nCh}채널이다")

    for (c <- 0 until math.min(nCh, nPins)) {
      val locs = MotorJ53Pins.perChannel(c)

      // 1) 출력 2핀 (in1/in2, PWM 포함) → 칩 출력을 FPGA 최상위 핀으로
      Seq("in1" -> (port.io.ch(c).in1, locs(0)),
          "in2" -> (port.io.ch(c).in2, locs(1))).foreach { case (name, (sig, loc)) =>
        val pin = IO(Output(Bool())).suggestName(s"motor${c}_${name}")
        pin := sig
        th.vcu118Outer.xdc.addPackagePin(pin, loc)
        th.vcu118Outer.xdc.addIOStandard(pin, "LVCMOS12")
      }

      // 2) 엔코더 입력 2핀 → 칩 입력으로. 동기화(2단 FF)는 칩 안에서 하므로 그대로 넘긴다.
      //    칩 입력은 반드시 드라이브해야 한다 (안 하면 FIRRTL 미초기화 에러).
      Seq("encA" -> (port.io.ch(c).encA, locs(2)),
          "encB" -> (port.io.ch(c).encB, locs(3))).foreach { case (name, (sig, loc)) =>
        val pin = IO(Input(Bool())).suggestName(s"motor${c}_${name}")
        sig := pin
        th.vcu118Outer.xdc.addPackagePin(pin, loc)
        th.vcu118Outer.xdc.addIOStandard(pin, "LVCMOS12")
      }

      // ena 는 핀으로 안 나간다 (칩 출력이라 미연결이어도 문제 없음 — 합성에서 제거된다)
    }

    // Synthesis-only configs can exercise every channel without allocating more I/O.
    // Looping both direction outputs back keeps the PWM and decoder logic observable
    // through ENCPOS. These signals are not a model of the motor or its encoder.
    for (c <- nPins until nCh) {
      val channel = port.io.ch(c)
      channel.encA := channel.in1
      channel.encB := channel.in2
    }
  }
}) {
  def this() = this(false)
}
