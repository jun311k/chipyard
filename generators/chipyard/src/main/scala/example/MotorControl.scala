package chipyard.example

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.{Parameters, Field, Config}
import freechips.rocketchip.prci._
import freechips.rocketchip.subsystem.{BaseSubsystem, PBUS}
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.regmapper.{RegField, RegFieldDesc}
import freechips.rocketchip.resources.SimpleDevice
import freechips.rocketchip.tilelink._

case class MotorParams(
    address: BigInt = 0x4000,
    pwmWidth: Int = 16, // duty/period 비트폭
    defaultPeriod: Int = 5000,// 100MHz / 5000 = 20kHz
    defaultDuty: Int = 2500 // duty 50%
)

case object MotorKey extends Field[Option[MotorParams]](None) // 필드는 config에서 켜고 끄는 스위치, 기본은 none

class MotorIO extends Bundle {
    // ena, in1, in2 각각 output
    val ena = Output(Bool())
    val in1 = Output(Bool())
    val in2 = Output(Bool())
}

class MotorTL(params: MotorParams, beatBytes: Int)(implicit p: Parameters)
    extends ClockSinkDomain(ClockSinkParameters())(p) {

  val device = new SimpleDevice("motor", Seq("ucbbar,motor"))
  val node = TLRegisterNode(Seq(AddressSet(params.address, 4096 - 1)), device, "reg/control", beatBytes = beatBytes)

  override lazy val module = new MotorImpl
  class MotorImpl extends Impl {
    val io = IO(new MotorIO)
    val w = params.pwmWidth
    withClockAndReset(clock, reset) {
        val enable = RegInit(0.U(1.W))
        val direction = RegInit(0.U(1.W))
        val duty = RegInit(params.defaultDuty.U(w.W))
        val period = RegInit(params.defaultPeriod.U(w.W))
        // 카운터
        val count = RegInit(0.U(w.W))
        when(count + 1.U >= period){ count := 0.U }
        .otherwise { count := count + 1.U }
        // PWM
        val pwm = count < duty

        // output
        io.ena := enable(0) & pwm
        io.in1 := enable(0) & ~direction(0)
        io.in2 := enable(0) & direction(0)

        // reg mapping (offset 디코더인 셈)
        node.regmap(
            0x00 -> Seq(
                RegField(1, enable), // 0x00의 bit0
                RegField(1, direction)), // 0x00의 bit1
            0x04 -> Seq(RegField(w, duty)),
            0x08 -> Seq(RegField(w, period)),
            0x0C -> Seq(RegField.r(w, count)))

    }
  }
}

trait CanHavePeripheryMotor { this: BaseSubsystem =>
  private val pbus = locateTLBusWrapper(PBUS)

  val motor = p(MotorKey) match {
    case Some(params) => {
      val motor = LazyModule(new MotorTL(params, pbus.beatBytes)(p))
      motor.clockNode := pbus.fixedClockNode
      pbus.coupleTo("motor") { motor.node := TLFragmenter(pbus.beatBytes, pbus.blockBytes) := _ }

      val motorIO = InModuleBody {
        val port = IO(new MotorIO).suggestName("motor_port")
        port := motor.module.io
        port
      }
      Some(motorIO)
    }
    case None => None
  }
}
class WithMotor(params: MotorParams = MotorParams()) extends Config((site, here, up) => {
  case MotorKey => Some(params)
})