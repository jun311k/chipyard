package chipyard

import org.chipsalliance.cde.config.{Config}

// ------------------------------
// Configs with MMIO accelerators
// ------------------------------

// DOC include start: FFTRocketConfig
class FFTRocketConfig extends Config(
  new chipyard.harness.WithDontTouchChipTopPorts(false) ++              // TODO: hack around dontTouch not working in SFC
  new fftgenerator.WithFFTGenerator(numPoints=8, width=16, decPt=8) ++ // add 8-point mmio fft at the default addr (0x2400) with 16bit fixed-point numbers.
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)
// DOC include end: FFTRocketConfig

// DOC include start: GCDTLRocketConfig
class GCDTLRocketConfig extends Config(
  new chipyard.example.WithGCD(useAXI4=false, useBlackBox=false) ++          // Use GCD Chisel, connect Tilelink
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)
// DOC include end: GCDTLRocketConfig

// DOC include start: GCDAXI4BlackBoxRocketConfig
class GCDAXI4BlackBoxRocketConfig extends Config(
  new chipyard.example.WithGCD(useAXI4=true, useBlackBox=true) ++            // Use GCD blackboxed verilog, connect by AXI4->Tilelink
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)
// DOC include end: GCDAXI4BlackBoxRocketConfig

class GCDHLSRocketConfig extends Config(
  new chipyard.example.WithGCD(useAXI4=false, useBlackBox=false, useHLS=true) ++
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)

// L298N 모터 MMIO peripheral 시뮬용 config (verilator/VCS).
//   - WithMotor             : peripheral(MotorKey) 켜기 (base=0x4000)
//   - WithMotorPunchthrough : ChipTop 경계로 motor IO 뽑기 (GCD busy와 동일 패턴, 시뮬에선 dangling)
//   - AbstractConfig 기반이라 HTIF/serial 있음 → printf/tohost 종료 동작 (FPGA config는 SerialTLKey=Nil이라 안 됨)
class MotorRocketConfig extends Config(
  new chipyard.harness.WithSimMotorPlant() ++       // 하네스 가짜 모터: PWM에 반응해 쿼드러처 생성 (폐루프 가능)
  new chipyard.iobinders.WithMotorPunchthrough ++
  new chipyard.example.WithMotor() ++
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)

// Saturn VPU + L298N 모터 결합 시뮬용 config (verilator/VCS).
//   - saturn VLEN=512/DLEN=256, VRF 2-bank 벡터유닛(VPU, VFPID 지원)으로 제어 연산 + WithMotor MMIO로 PWM 출력
//   - Gemmini 제외 (VPU + 모터만). 님 VPU 기준 config(FireSimSaturnConfig가 쓰는 REFV512D256)에
//     모터 peripheral을 얹은 형태. VLEN=512, DLEN=256.
//   - DLEN=256 필수: CustomExecutionUnit(VFPID)이 256b element group의 lane 0~3(double)/0~6(float)을
//     하드코딩으로 읽으므로 dLen<256이면 bit index out-of-range로 elaboration 실패.
//   - AbstractConfig 기반이라 HTIF/serial 있음 → printf/tohost 종료 동작
class SaturnMotorRocketConfig extends Config(
  new chipyard.harness.WithSimMotorPlant() ++                                               // 하네스 가짜 모터 (PWM 반응형 → 폐루프 데모 가능)
  new chipyard.iobinders.WithMotorPunchthrough ++                                           // ChipTop 경계로 motor IO 뽑기
  new chipyard.example.WithMotor() ++                                                       // 모터 peripheral (base=0x4000, 2채널+엔코더)
  new saturn.rocket.WithRocketVectorUnit(512, 256, saturn.common.VectorParams.refParams.copy(vrfBanking = 2, enableVFPID = true)) ++ // Saturn VPU (VLEN=512, DLEN=256, VRF 2-bank, VFPID enabled)
  new chipyard.config.WithSystemBusWidth(256) ++                                            // DLEN=256에 맞춰 SBus 폭 확대
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)

// DOC include start: InitZeroRocketConfig
class InitZeroRocketConfig extends Config(
  new chipyard.example.WithInitZero(0x88000000L, 0x1000L) ++   // add InitZero
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)
// DOC include end: InitZeroRocketConfig

class StreamingPassthroughRocketConfig extends Config(
  new chipyard.example.WithStreamingPassthrough ++          // use top with tilelink-controlled streaming passthrough
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)

// DOC include start: StreamingFIRRocketConfig
class StreamingFIRRocketConfig extends Config (
  new chipyard.example.WithStreamingFIR ++                  // use top with tilelink-controlled streaming FIR
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)
// DOC include end: StreamingFIRRocketConfig

class SmallNVDLARocketConfig extends Config(
  new nvidia.blocks.dla.WithNVDLA("small") ++               // add a small NVDLA
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)

class LargeNVDLARocketConfig extends Config(
  new nvidia.blocks.dla.WithNVDLA("large", true) ++         // add a large NVDLA with synth. rams
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)

class ManyMMIOAcceleratorRocketConfig extends Config(
  new chipyard.example.WithInitZero(0x88000000L, 0x1000L) ++   // add InitZero
  new chipyard.harness.WithDontTouchChipTopPorts(false) ++   // TODO: hack around dontTouch not working in SFC
  new fftgenerator.WithFFTGenerator(numPoints=8, width=16, decPt=8) ++ // add 8-point mmio fft at the default addr (0x2400) with 16bit fixed-point numbers.
  new chipyard.example.WithStreamingPassthrough ++          // use top with tilelink-controlled streaming passthrough
  new chipyard.example.WithStreamingFIR ++                  // use top with tilelink-controlled streaming FIR
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)
