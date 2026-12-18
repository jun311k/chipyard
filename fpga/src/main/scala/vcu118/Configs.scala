package chipyard.fpga.vcu118

import sys.process._
import saturn.common.{VectorParams}
import org.chipsalliance.cde.config.{Config, Field, Parameters}
import freechips.rocketchip.subsystem.{SystemBusKey, PeripheryBusKey, ControlBusKey, ExtMem}
import freechips.rocketchip.devices.debug.{DebugModuleKey, ExportDebug, JTAG}
import freechips.rocketchip.devices.tilelink.{DevNullParams, BootROMLocated}
import freechips.rocketchip.diplomacy.{RegionType, AddressSet}
import freechips.rocketchip.resources.{DTSModel, DTSTimebase}

import sifive.blocks.devices.spi.{PeripherySPIKey, SPIParams}
import sifive.blocks.devices.uart.{PeripheryUARTKey, UARTParams}

import sifive.fpgashells.shell.{DesignKey}
import sifive.fpgashells.shell.xilinx.{VCU118ShellPMOD, VCU118DDRSize}

import testchipip.serdes.{SerialTLKey}

import chipyard._
import chipyard.harness._

class WithDefaultPeripherals extends Config((site, here, up) => {
  case PeripheryUARTKey => List(UARTParams(address = BigInt(0x64000000L)))
  case PeripherySPIKey => List(SPIParams(rAddress = BigInt(0x64001000L)))
  case VCU118ShellPMOD => "SDIO"
})

// 부트롬(sdboot)이 SD 섹터34부터 0x80000000 으로 무조건 복사하는 바이트 수.
// 실제 payload 크기를 모르므로 이 값만큼 항상 읽는다 → 부팅 시간을 그대로 결정한다.
// 400kHz SPI 기준 1MiB ≈ 21초, 30MiB ≈ 10분.
//   리눅스 이미지(~28MiB) → 30MiB(기본값)
//   베어메탈(수십 KB)     → WithSDBootPayloadBytes(1 << 20) 로 줄일 것
case object SDBootPayloadBytesKey extends Field[BigInt](BigInt(30) << 20)

class WithSDBootPayloadBytes(bytes: BigInt) extends Config((site, here, up) => {
  case SDBootPayloadBytesKey => bytes
})

class WithSystemModifications extends Config((site, here, up) => {
  case DTSTimebase => BigInt((1e6).toLong)
  case BootROMLocated(x) => up(BootROMLocated(x), site).map { p =>
    // invoke makefile for sdboot
    val freqMHz = (site(SystemBusKey).dtsFrequency.get / (1000 * 1000)).toLong
    val payloadB = site(SDBootPayloadBytesKey)
    val make = s"make -C fpga/src/main/resources/vcu118/sdboot PBUS_CLK=${freqMHz} PAYLOAD_SIZE_B=${payloadB} bin"
    require (make.! == 0, "Failed to build bootrom")
    p.copy(hang = 0x10000, contentFileName = s"./fpga/src/main/resources/vcu118/sdboot/build/sdboot.bin")
  }
  case ExtMem => up(ExtMem, site).map(x => x.copy(master = x.master.copy(size = site(VCU118DDRSize)))) // set extmem to DDR size
  case SerialTLKey => Nil // remove serialized tl port
})

// DOC include start: AbstractVCU118 and Rocket
class WithVCU118Tweaks extends Config(
  // clocking
  new chipyard.harness.WithAllClocksFromHarnessClockInstantiator ++
  new chipyard.clocking.WithPassthroughClockGenerator ++
  new chipyard.config.WithUniformBusFrequencies(100) ++
  new WithFPGAFrequency(100) ++ // default 100MHz freq
  // harness binders
  new WithUART ++
  new WithSPISDCard ++
  new WithDDRMem ++
  new WithJTAG ++
  // other configuration
  new WithDefaultPeripherals ++
  new chipyard.config.WithTLBackingMemory ++ // use TL backing memory
  new WithSystemModifications ++ // setup busses, use sdboot bootrom, setup ext. mem. size
  new freechips.rocketchip.subsystem.WithoutTLMonitors ++
  new freechips.rocketchip.subsystem.WithNMemoryChannels(1)
)

class RocketVCU118Config extends Config(
  new WithVCU118Tweaks ++
  new chipyard.RocketConfig
)
// DOC include end: AbstractVCU118 and Rocket

class BoomVCU118Config extends Config(
  new WithFPGAFrequency(50) ++
  new WithVCU118Tweaks ++
  new chipyard.MegaBoomV3Config
)


class WithFPGAFrequency(fMHz: Double) extends Config(
  new chipyard.harness.WithHarnessBinderClockFreqMHz(fMHz) ++
  new chipyard.config.WithSystemBusFrequency(fMHz) ++
  new chipyard.config.WithPeripheryBusFrequency(fMHz) ++
  new chipyard.config.WithControlBusFrequency(fMHz) ++
  new chipyard.config.WithFrontBusFrequency(fMHz) ++
  new chipyard.config.WithMemoryBusFrequency(fMHz)
)

class WithFPGAFreq25MHz extends WithFPGAFrequency(25)
class WithFPGAFreq50MHz extends WithFPGAFrequency(50)
class WithFPGAFreq75MHz extends WithFPGAFrequency(75)
class WithFPGAFreq100MHz extends WithFPGAFrequency(100)

class UnstopXInhibitCycleRocketWontolicVCU118Config extends Config(
  new WithFPGAFrequency(50) ++
  new WithVCU118Tweaks ++
  new gemmini.DefaultGemminiConfig ++
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)

class RocketWontolicSaturnVCU118Config extends Config(
  new WithFPGAFrequency(50) ++
  new WithVCU118Tweaks ++
  new gemmini.DefaultGemminiConfig ++
  new saturn.rocket.WithRocketVectorUnit(256, 64, VectorParams.refParams) ++
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)

class AraRocketWontolicVCU118Config extends Config(
  new WithFPGAFrequency(50) ++
  new WithVCU118Tweaks ++
  new gemmini.DefaultGemminiConfig ++
  new ara.WithAraRocketVectorUnit(4096, 2) ++
  new freechips.rocketchip.rocket.WithNHugeCores(1) ++
  new chipyard.config.AbstractConfig)

// 모터 peripheral 2채널 (MotorParams 기본값 nChannels=2), J53 6핀.
// 엔코더 A/B 입력은 하네스에서 tie-off — 엔코더 모터 미도착이라 개루프 전용이다.
// 부트롬 payload 는 기본 30MiB → SD 리눅스 부팅 가능 (software/motor-linux/motor.c).
class RocketMotorVCU118Config extends Config(
  new chipyard.fpga.vcu118.WithMotorHarness ++       // ③ J53 핀 연결
  new chipyard.iobinders.WithMotorPunchthrough ++    // ② ChipTop IO 뚫기
  new chipyard.example.WithMotor ++                  // ① 모터 peripheral 켜기
  new WithFPGAFreq75MHz ++                            // 100MHz setup 타이밍 -0.184ns 실패 → 75MHz로 여유 확보
  new RocketVCU118Config                             // 베이스 (Rocket + VCU118)
)

// 베어메탈용. 위와 동일하되 부트롬 payload 를 1MiB 로 줄여 부팅을 ~10분 → ~20초로 단축.
// ⚠ 리눅스 이미지(~28MiB)는 앞 1MiB 만 로드되어 부팅 못 한다 → 리눅스는 RocketMotorVCU118Config.
// 올릴 프로그램: software/motor-baremetal (UART 모니터). SD 섹터34에 .bin 을 dd.
class RocketMotorBaremetalVCU118Config extends Config(
  new chipyard.fpga.vcu118.WithSDBootPayloadBytes(BigInt(1) << 20) ++
  new RocketMotorVCU118Config
)

// 벡터 실측 및 Linux용: 모터 + Saturn VPU + VFPID.
// 벡터 파라미터는 시뮬 구성(SaturnMotorRocketConfig)과 동일하게 VLEN=512/DLEN=256/SBus 256,
// VRF=2 banks. VLEN/DLEN과 VFPID 파이프라인은 보존하되, VCU118에서 4-bank VRF 주변의
// 배선 혼잡을 줄이기 위한 구현 선택이다.
// — 시뮬에서 얻은 RVV/VFPID 수치와 직접 비교하기 위함이다.
// 주파수는 Saturn 전례(RocketWontolicSaturnVCU118Config)를 따라 50MHz.
// ⚠ 펌웨어는 CPU_HZ=50000000 으로 다시 빌드할 것 (지연 길이·ns 환산이 어긋난다).
class RocketMotorSaturnVCU118Config extends Config(
  // OpenSBI + Linux + BusyBox flat image(~28MiB)를 SD에서 온전히 읽는다.
  new chipyard.fpga.vcu118.WithSDBootPayloadBytes(BigInt(30) << 20) ++
  new chipyard.fpga.vcu118.WithMotorHarness ++
  new chipyard.iobinders.WithMotorPunchthrough ++
  new chipyard.example.WithMotor ++
  new saturn.rocket.WithRocketVectorUnit(512, 256, VectorParams.refParams.copy(vrfBanking = 2, enableVFPID = true)) ++
  new chipyard.config.WithSystemBusWidth(256) ++
  new WithFPGAFrequency(50) ++
  new RocketVCU118Config
)

// MotorControl scaling build. J53 carries channels 0/1; channels 2..31 loop back
// internally so Vivado implements both the PWM outputs and encoder logic.
class RocketMotor32SaturnVCU118Config extends Config(
  new chipyard.fpga.vcu118.WithMotorHarness(loopbackExtraChannels = true) ++
  new chipyard.example.WithMotor(chipyard.example.MotorParams(nChannels = 32)) ++
  new RocketMotorSaturnVCU118Config
)

// 기준 bitstream용: 모터 controller와 표준 RVV만 포함한다.
// VLEN=512/DLEN=256은 유지하고, VFPID custom sequencer/execution unit은 생략한다.
class RocketMotorRVVVCU118Config extends Config(
  new chipyard.fpga.vcu118.WithSDBootPayloadBytes(BigInt(1) << 20) ++
  new chipyard.fpga.vcu118.WithMotorHarness ++
  new chipyard.iobinders.WithMotorPunchthrough ++
  new chipyard.example.WithMotor ++
  new saturn.rocket.WithRocketVectorUnit(512, 256, VectorParams.refParams) ++
  new chipyard.config.WithSystemBusWidth(256) ++
  new WithFPGAFrequency(50) ++
  new RocketVCU118Config
)
