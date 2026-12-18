package chipyard.example

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.{Parameters, Field, Config}
import freechips.rocketchip.prci._
import freechips.rocketchip.subsystem.{BaseSubsystem, PBUS}
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.regmapper.{RegField, RegFieldDesc, RegWriteFn}
import freechips.rocketchip.resources.SimpleDevice
import freechips.rocketchip.tilelink._

// ── 파라미터 ────────────────────────────────────────────────
// nChannels 로 모터 개수를 정한다. 지금은 2개.
// 각 채널은 channelStride(0x20) 간격으로 레지스터 블록을 갖는다.
case class MotorParams(
    address: BigInt = 0x4000,
    nChannels: Int = 2,        // 모터 개수
    pwmWidth: Int = 16,        // duty/period 비트폭
    encWidth: Int = 32,        // 엔코더 위치 카운터 비트폭 (SW에서 int32_t로 캐스팅 → 2의 보수)
    channelStride: Int = 0x20, // 채널당 레지스터 블록 간격 (바이트)
    defaultPeriod: Int = 5000, // pbus_clk / 5000 (75MHz→15kHz, 50MHz→10kHz)
    defaultDuty: Int = 2500    // duty 50%
)

case object MotorKey extends Field[Option[MotorParams]](None)

// ── IO: 채널 하나가 갖는 신호 ───────────────────────────────
// 출력: ena/in1/in2 (드라이버로 나감)
// 입력: encA/encB   (엔코더 A/B, 칩 밖에서 들어옴)
class MotorChannelIO extends Bundle {
  val ena  = Output(Bool())
  val in1  = Output(Bool())
  val in2  = Output(Bool())
  val encA = Input(Bool())
  val encB = Input(Bool())
}

// 전체 IO = 채널 IO 의 Vec
class MotorIO(val nChannels: Int) extends Bundle {
  val ch = Vec(nChannels, new MotorChannelIO)
}

class MotorTL(params: MotorParams, beatBytes: Int)(implicit p: Parameters)
    extends ClockSinkDomain(ClockSinkParameters())(p) {

  val device = new SimpleDevice("motor", Seq("ucbbar,motor"))
  val node = TLRegisterNode(
    Seq(AddressSet(params.address, 4096 - 1)),
    device, "reg/control", beatBytes = beatBytes)

  override lazy val module = new MotorImpl
  class MotorImpl extends Impl {
    val io = IO(new MotorIO(params.nChannels))
    val w  = params.pwmWidth
    val ew = params.encWidth

    withClockAndReset(clock, reset) {
      // ILA observes the accepted DUTY MMIO writes, not the PWM waveform.  The
      // signals stay internal to the FPGA; dontTouch preserves their names for
      // the post-synthesis ILA insertion script.
      val ilaClock = Wire(Clock()).suggestName("ila_clock")
      val ilaDutyWrite = Wire(Vec(params.nChannels, Bool())).suggestName("ila_duty_write")
      val ilaDuty = Wire(Vec(params.nChannels, UInt(w.W))).suggestName("ila_duty")
      ilaClock := clock
      dontTouch(ilaClock)
      dontTouch(ilaDutyWrite)
      dontTouch(ilaDuty)

      // 채널별 regmap 항목을 모아둘 버퍼: RegField.Map = (오프셋, Seq[RegField])
      val allFields = scala.collection.mutable.ArrayBuffer[RegField.Map]()

      for (c <- 0 until params.nChannels) {
        val base = c * params.channelStride

        // ── 설정 레지스터 (CPU가 write, 실제 플립플롭) ──
        val enable    = RegInit(0.U(1.W))
        val direction = RegInit(0.U(1.W))
        val duty      = RegInit(params.defaultDuty.U(w.W))
        val period    = RegInit(params.defaultPeriod.U(w.W))
        val dutyWrite = WireDefault(false.B)
        ilaDutyWrite(c) := dutyWrite
        ilaDuty(c) := duty

        // ── PWM 생성 ──
        val count = RegInit(0.U(w.W))
        when(count + 1.U >= period) { count := 0.U }
          .otherwise { count := count + 1.U }
        val pwm = count < duty

        // 실물 VCU118 배선은 J53 핀 수(8) 때문에 ENA/ENB 를 L298N 모듈 점퍼로 5V 고정하고
        // in1/in2 에 PWM 을 싣는다 (sign-magnitude, 2026-09-03):
        //   정회전: in1=PWM, in2=0   역회전: in1=0, in2=PWM   enable=0: 둘 다 0 (브레이크)
        // ena 출력은 ENA 배선 호환 + 시뮬 플랜트(WithSimMotorPlant 의 ena&in1 판정)용으로 유지.
        io.ch(c).ena := enable(0) & pwm
        io.ch(c).in1 := enable(0) & ~direction(0) & pwm
        io.ch(c).in2 := enable(0) &  direction(0) & pwm

        // ── 엔코더 입력: 2단 FF 동기화 (메타스테이빌리티 방지) ──
        // 리셋값 false.B: 미초기화 FF의 부팅 직후 스퓨리어스 ±1 카운트 방지
        val aSync = RegNext(RegNext(io.ch(c).encA, false.B), false.B)
        val bSync = RegNext(RegNext(io.ch(c).encB, false.B), false.B)
        // 직전 A/B 값 (천이 검출용)
        val aPrev = RegNext(aSync, false.B)
        val bPrev = RegNext(bSync, false.B)

        // ── quadrature 디코더: A/B 위상차로 방향 판별 후 카운트 ──
        // 표준 4x 디코딩. up = (aPrev ^ bSync), down = (bPrev ^ aSync) 형태의
        // 대표적 구현. 한 방향이면 +1, 반대면 -1. 동시 천이(글리치)는 무시.
        val position = RegInit(0.U(ew.W))
        val up   =  (aPrev ^ bSync) & ~(bPrev ^ aSync)
        val down =  (bPrev ^ aSync) & ~(aPrev ^ bSync)
        when(up)        { position := position + 1.U }
          .elsewhen(down) { position := position - 1.U }

        // ── regmap 오프셋 배치 (채널 base 기준) ──
        //   base+0x00 : bit0=enable, bit1=direction
        //   base+0x04 : duty
        //   base+0x08 : period
        //   base+0x0C : PWM count (읽기전용, 디버그용)
        //   base+0x10 : 엔코더 position (RW — 쓰면 그 값으로 설정, 홈잉/제로화용)
        //               regmap의 write when()이 위 디코더 when()보다 뒤에 생성되므로
        //               같은 사이클에 충돌하면 SW write가 우선한다 (last-connect-wins).
        allFields += (base + 0x00) -> Seq(
          RegField(1, enable,    RegFieldDesc(s"enable$c", "motor enable")),
          RegField(1, direction, RegFieldDesc(s"dir$c",    "direction")))
        allFields += (base + 0x04) -> Seq(RegField(w, duty, RegWriteFn((valid, data) => {
          dutyWrite := valid
          when(valid) { duty := data }
          true.B
        }), RegFieldDesc(s"duty$c", "PWM duty")))
        allFields += (base + 0x08) -> Seq(RegField(w, period, RegFieldDesc(s"period$c", "PWM period")))
        allFields += (base + 0x0C) -> Seq(RegField.r(w,  count,    RegFieldDesc(s"pwmcnt$c", "PWM counter", volatile = true)))
        allFields += (base + 0x10) -> Seq(RegField(ew, position,  RegFieldDesc(s"encpos$c", "encoder position", volatile = true)))
      }

      node.regmap(allFields.toSeq: _*)
    }
  }
}

trait CanHavePeripheryMotor { this: BaseSubsystem =>
  private val pbus = locateTLBusWrapper(PBUS)

  val motor = p(MotorKey) match {
    case Some(params) => {
      val motor = LazyModule(new MotorTL(params, pbus.beatBytes)(p))
      motor.clockNode := pbus.fixedClockNode
      pbus.coupleTo("motor") {
        motor.node := TLFragmenter(pbus.beatBytes, pbus.blockBytes) := _
      }

      val motorIO = InModuleBody {
        val port = IO(new MotorIO(params.nChannels)).suggestName("motor_port")
        // MotorIO에 입력(encA/encB)이 섞여 있어 단방향 :=는 불가 → 양방향 <>
        port <> motor.module.io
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
