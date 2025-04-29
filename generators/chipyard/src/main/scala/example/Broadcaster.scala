package chipyard.example

import sys.process._

import chisel3._
import chisel3.util._
import chisel3.experimental.{IntParam, BaseModule}
import freechips.rocketchip.amba.axi4._
import freechips.rocketchip.prci._
import freechips.rocketchip.subsystem.{BaseSubsystem, PBUS}
import org.chipsalliance.cde.config.{Parameters, Field, Config}
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.regmapper.{HasRegMap, RegField}
import freechips.rocketchip.tilelink._
import freechips.rocketchip.util.UIntIsOneOf

// DOC include start: Broadcaster params
case class BroadcasterParams(
  numOutputs: Int = 2,
  address: BigInt,
  width: Int = 64,
  binaryPoint: Int = 18)
// DOC include end: Broadcaster params

// DOC include start: Broadcaster key
case object BroadcasterKey extends Field[Option[BroadcasterParams]](None)
// DOC include end: Broadcaster key

class BroadcasterIO(val fixed_width: Int, val binaryPoint: Int, val numOutputs: Int) extends Bundle {
  val clock = Input(Clock())
  val reset = Input(Bool())

    val triangleV0X = Flipped(Decoupled(UInt(fixed_width.W)))
    val triangleV0Y = Flipped(Decoupled(UInt(fixed_width.W)))
    val triangleV0Z = Flipped(Decoupled(UInt(fixed_width.W)))
    val triangleV1X = Flipped(Decoupled(UInt(fixed_width.W)))
    val triangleV1Y = Flipped(Decoupled(UInt(fixed_width.W)))
    val triangleV1Z = Flipped(Decoupled(UInt(fixed_width.W)))
    val triangleV2X = Flipped(Decoupled(UInt(fixed_width.W)))
    val triangleV2Y = Flipped(Decoupled(UInt(fixed_width.W)))
    val triangleV2Z = Flipped(Decoupled(UInt(fixed_width.W)))

    val input_done = Input(Bool())

    val out = Vec(numOutputs, new Bundle {
        val triangleV0X = Decoupled(UInt(fixed_width.W))
        val triangleV0Y = Decoupled(UInt(fixed_width.W))
        val triangleV0Z = Decoupled(UInt(fixed_width.W))
        val triangleV1X = Decoupled(UInt(fixed_width.W))
        val triangleV1Y = Decoupled(UInt(fixed_width.W))
        val triangleV1Z = Decoupled(UInt(fixed_width.W))
        val triangleV2X = Decoupled(UInt(fixed_width.W))
        val triangleV2Y = Decoupled(UInt(fixed_width.W))
        val triangleV2Z = Decoupled(UInt(fixed_width.W))

        val input_done        = Output(Bool())
    })

  val busy   = Output(Bool())
}

class BroadcasterTopIO extends Bundle {
  val Broadcaster_busy = Output(Bool())
}

trait HasBroadcasterTopIO {
  def io: BroadcasterTopIO
}

// DOC include start: Broadcaster chisel
class BroadcasterMMIOChiselModule(val fixed_width: Int, val binaryPoint: Int, val numOutputs: Int, val fifoDepth: Int = 64) extends Module {
    val io = IO(new BroadcasterIO(fixed_width, binaryPoint, numOutputs))

    for (i <- 0 until numOutputs) {
        io.out(i).triangleV0X.valid := io.triangleV0X.valid
        io.out(i).triangleV0X.bits  := io.triangleV0X.bits
        io.triangleV0X.ready        := io.out(i).triangleV0X.ready

        io.out(i).triangleV0Y.valid := io.triangleV0Y.valid
        io.out(i).triangleV0Y.bits  := io.triangleV0Y.bits
        io.triangleV0Y.ready        := io.out(i).triangleV0Y.ready

        io.out(i).triangleV0Z.valid := io.triangleV0Z.valid
        io.out(i).triangleV0Z.bits  := io.triangleV0Z.bits
        io.triangleV0Z.ready        := io.out(i).triangleV0Z.ready

        io.out(i).triangleV1X.valid := io.triangleV1X.valid
        io.out(i).triangleV1X.bits  := io.triangleV1X.bits
        io.triangleV1X.ready        := io.out(i).triangleV1X.ready

        io.out(i).triangleV1Y.valid := io.triangleV1Y.valid
        io.out(i).triangleV1Y.bits  := io.triangleV1Y.bits
        io.triangleV1Y.ready        := io.out(i).triangleV1Y.ready

        io.out(i).triangleV1Z.valid := io.triangleV1Z.valid
        io.out(i).triangleV1Z.bits  := io.triangleV1Z.bits
        io.triangleV1Z.ready        := io.out(i).triangleV1Z.ready

        io.out(i).triangleV2X.valid := io.triangleV2X.valid
        io.out(i).triangleV2X.bits  := io.triangleV2X.bits
        io.triangleV2X.ready        := io.out(i).triangleV2X.ready

        io.out(i).triangleV2Y.valid := io.triangleV2Y.valid
        io.out(i).triangleV2Y.bits  := io.triangleV2Y.bits
        io.triangleV2Y.ready        := io.out(i).triangleV2Y.ready

        io.out(i).triangleV2Z.valid := io.triangleV2Z.valid
        io.out(i).triangleV2Z.bits  := io.triangleV2Z.bits
        io.triangleV2Z.ready        := io.out(i).triangleV2Z.ready

        io.out(i).input_done := io.input_done
    }

    io.busy := false.B
}
// DOC include end: Broadcaster chisel

// DOC include start: Broadcaster router
class BroadcasterTL(params: BroadcasterParams, beatBytes: Int)(implicit p: Parameters) extends ClockSinkDomain(ClockSinkParameters())(p) {
  val device = new SimpleDevice("Broadcaster", Seq("ucbbar,Broadcaster")) 
  val node = TLRegisterNode(Seq(AddressSet(params.address, 0x7FF)), device, "reg/control", beatBytes=beatBytes)

  override lazy val module = new BroadcasterImpl
  class BroadcasterImpl extends Impl with HasBroadcasterTopIO {
    val io = IO(new BroadcasterTopIO)
    withClockAndReset(clock, reset) {

        // input fifos
      val q_triangleV0X = Module(new Queue(UInt(params.width.W), 64))
        val q_triangleV0Y = Module(new Queue(UInt(params.width.W), 64))
        val q_triangleV0Z = Module(new Queue(UInt(params.width.W), 64))
        val q_triangleV1X = Module(new Queue(UInt(params.width.W), 64))
        val q_triangleV1Y = Module(new Queue(UInt(params.width.W), 64))
        val q_triangleV1Z = Module(new Queue(UInt(params.width.W), 64))
        val q_triangleV2X = Module(new Queue(UInt(params.width.W), 64))
        val q_triangleV2Y = Module(new Queue(UInt(params.width.W), 64))
        val q_triangleV2Z = Module(new Queue(UInt(params.width.W), 64))

        val input_done = Reg(Bool())

        // output fifos
       val q_triangleV0Xs = Seq.fill(params.numOutputs)(Module(new Queue(UInt(params.width.W), 64)))
        val q_triangleV0Ys = Seq.fill(params.numOutputs)(Module(new Queue(UInt(params.width.W), 64)))
        val q_triangleV0Zs = Seq.fill(params.numOutputs)(Module(new Queue(UInt(params.width.W), 64)))
        val q_triangleV1Xs = Seq.fill(params.numOutputs)(Module(new Queue(UInt(params.width.W), 64)))
        val q_triangleV1Ys = Seq.fill(params.numOutputs)(Module(new Queue(UInt(params.width.W), 64)))
        val q_triangleV1Zs = Seq.fill(params.numOutputs)(Module(new Queue(UInt(params.width.W), 64)))
        val q_triangleV2Xs = Seq.fill(params.numOutputs)(Module(new Queue(UInt(params.width.W), 64)))
        val q_triangleV2Ys = Seq.fill(params.numOutputs)(Module(new Queue(UInt(params.width.W), 64)))
        val q_triangleV2Zs = Seq.fill(params.numOutputs)(Module(new Queue(UInt(params.width.W), 64)))

        val input_dones = Seq.fill(params.numOutputs)(Reg(Bool()))
        val output_valids = Seq.fill(params.numOutputs)(Reg(Bool()))

      val impl = Module(new BroadcasterMMIOChiselModule(params.width, params.binaryPoint, params.numOutputs))
      val impl_io = impl.io

        impl_io.input_done := input_done

        impl_io.triangleV0X <> q_triangleV0X.io.deq
        impl_io.triangleV0Y <> q_triangleV0Y.io.deq
        impl_io.triangleV0Z <> q_triangleV0Z.io.deq
        impl_io.triangleV1X <> q_triangleV1X.io.deq
        impl_io.triangleV1Y <> q_triangleV1Y.io.deq
        impl_io.triangleV1Z <> q_triangleV1Z.io.deq
        impl_io.triangleV2X <> q_triangleV2X.io.deq
        impl_io.triangleV2Y <> q_triangleV2Y.io.deq
        impl_io.triangleV2Z <> q_triangleV2Z.io.deq

        for (i <- 0 until params.numOutputs) {
            impl_io.out(i).triangleV0X <> q_triangleV0Xs(i).io.enq
            impl_io.out(i).triangleV0Y <> q_triangleV0Ys(i).io.enq
            impl_io.out(i).triangleV0Z <> q_triangleV0Zs(i).io.enq
            impl_io.out(i).triangleV1X <> q_triangleV1Xs(i).io.enq
            impl_io.out(i).triangleV1Y <> q_triangleV1Ys(i).io.enq
            impl_io.out(i).triangleV1Z <> q_triangleV1Zs(i).io.enq
            impl_io.out(i).triangleV2X <> q_triangleV2Xs(i).io.enq
            impl_io.out(i).triangleV2Y <> q_triangleV2Ys(i).io.enq
            impl_io.out(i).triangleV2Z <> q_triangleV2Zs(i).io.enq
            input_dones(i) := input_done
            output_valids(i) := q_triangleV0Xs(i).io.deq.valid && q_triangleV0Ys(i).io.deq.valid && q_triangleV0Zs(i).io.deq.valid && q_triangleV1Xs(i).io.deq.valid && q_triangleV1Ys(i).io.deq.valid && q_triangleV1Zs(i).io.deq.valid && q_triangleV2Xs(i).io.deq.valid && q_triangleV2Ys(i).io.deq.valid && q_triangleV2Zs(i).io.deq.valid
        }

      impl_io.clock := clock
      impl_io.reset := reset.asBool

      io.Broadcaster_busy := impl_io.busy

      val inputRegMap = Seq(
        0x00 -> Seq(RegField.w(64, q_triangleV0X.io.enq)),
        0x08 -> Seq(RegField.w(64, q_triangleV0Y.io.enq)),
        0x10 -> Seq(RegField.w(64, q_triangleV0Z.io.enq)),
        0x18 -> Seq(RegField.w(64, q_triangleV1X.io.enq)),
        0x20 -> Seq(RegField.w(64, q_triangleV1Y.io.enq)),
        0x28 -> Seq(RegField.w(64, q_triangleV1Z.io.enq)),
        0x30 -> Seq(RegField.w(64, q_triangleV2X.io.enq)),
        0x38 -> Seq(RegField.w(64, q_triangleV2Y.io.enq)),
        0x40 -> Seq(RegField.w(64, q_triangleV2Z.io.enq)),
        0x48 -> Seq(RegField.w(1, input_done))
        )

        val outputRegMap = (0 until params.numOutputs).flatMap { i =>
        val base = 0x50 + i * 0x58
        Seq(
            base + 0x00 -> Seq(RegField.r(64, q_triangleV0Xs(i).io.deq)),
            base + 0x08 -> Seq(RegField.r(64, q_triangleV0Ys(i).io.deq)),
            base + 0x10 -> Seq(RegField.r(64, q_triangleV0Zs(i).io.deq)),
            base + 0x18 -> Seq(RegField.r(64, q_triangleV1Xs(i).io.deq)),
            base + 0x20 -> Seq(RegField.r(64, q_triangleV1Ys(i).io.deq)),
            base + 0x28 -> Seq(RegField.r(64, q_triangleV1Zs(i).io.deq)),
            base + 0x30 -> Seq(RegField.r(64, q_triangleV2Xs(i).io.deq)),
            base + 0x38 -> Seq(RegField.r(64, q_triangleV2Ys(i).io.deq)),
            base + 0x40 -> Seq(RegField.r(64, q_triangleV2Zs(i).io.deq)),
            base + 0x48 -> Seq(RegField.r(1, input_dones(i))),
            base + 0x50 -> Seq(RegField.r(1, output_valids(i)))
        )
        }

        node.regmap((inputRegMap ++ outputRegMap): _*)
    }
  }
}

// DOC include start: Broadcaster lazy trait
trait CanHavePeripheryBroadcaster { this: BaseSubsystem =>
  private val portName = "Broadcaster"

  private val pbus = locateTLBusWrapper(PBUS)

  val Broadcaster_busy = p(BroadcasterKey) match {
    case Some(params) => {
      val Broadcaster = LazyModule(new BroadcasterTL(params, pbus.beatBytes)(p))
        Broadcaster.clockNode := pbus.fixedClockNode
        pbus.coupleTo(portName) { Broadcaster.node := TLFragmenter(pbus.beatBytes, pbus.blockBytes) := _ }

      val Broadcaster_busy = InModuleBody {
        val busy = IO(Output(Bool())).suggestName("Broadcaster_busy")
        busy := Broadcaster.module.io.Broadcaster_busy
        busy
      }
      Some(Broadcaster_busy)
    }
    case None => None
  }

}
// DOC include end: Broadcaster lazy trait

// DOC include start: Broadcaster config fragment
class WithBroadcaster(address_in: BigInt) extends Config((site, here, up) => {
  case BroadcasterKey => {
    Some(BroadcasterParams(address = address_in))
  }
})
// DOC include end: Broadcaster config fragment
