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

// DOC include start: FrameBuffer params
case class FrameBufferParams(
  numOutputs: Int = 2,
  address: BigInt,
  width: Int = 64,
  binaryPoint: Int = 18)
// DOC include end: FrameBuffer params

// DOC include start: FrameBuffer key
case object FrameBufferKey extends Field[Option[FrameBufferParams]](None)
// DOC include end: FrameBuffer key

class FrameBufferIO(val fixed_width: Int, val binaryPoint: Int, val numOutputs: Int) extends Bundle {
  val clock = Input(Clock())
  val reset = Input(Bool())

    val in = Vec(numOutputs, Flipped(Decoupled(UInt(fixed_width.W))))
    val out = Decoupled(UInt(fixed_width.W))

  val busy   = Output(Bool())
}

class FrameBufferTopIO extends Bundle {
  val FrameBuffer_busy = Output(Bool())
}

trait HasFrameBufferTopIO {
  def io: FrameBufferTopIO
}

// DOC include start: FrameBuffer chisel
class FrameBufferMMIOChiselModule(val fixed_width: Int, val binaryPoint: Int, val numOutputs: Int, val fifoDepth: Int = 2000) extends Module {
    val io = IO(new FrameBufferIO(fixed_width, binaryPoint, numOutputs))

    // Round-robin arbiter to pick one valid input at a time
    val arb = Module(new RRArbiter(UInt(fixed_width.W), numOutputs))

    // Connect inputs to the arbiter
    for (i <- 0 until numOutputs) {
        arb.io.in(i) <> io.in(i)
    }

    // Output of the arbiter goes to the output FIFO
    val outQueue = Module(new Queue(UInt(64.W), fifoDepth))

    outQueue.io.enq.valid := arb.io.out.valid
    outQueue.io.enq.bits := arb.io.out.bits
    arb.io.out.ready := outQueue.io.enq.ready

    // Connect the output FIFO to the module's output
    io.out <> outQueue.io.deq

    io.busy := false.B
}
// DOC include end: FrameBuffer chisel

// DOC include start: FrameBuffer router
class FrameBufferTL(params: FrameBufferParams, beatBytes: Int)(implicit p: Parameters) extends ClockSinkDomain(ClockSinkParameters())(p) {
  val device = new SimpleDevice("FrameBuffer", Seq("ucbbar,FrameBuffer")) 
  val node = TLRegisterNode(Seq(AddressSet(params.address, 0x7FF)), device, "reg/control", beatBytes=beatBytes)

  override lazy val module = new FrameBufferImpl
  class FrameBufferImpl extends Impl with HasFrameBufferTopIO {
    val io = IO(new FrameBufferTopIO)
    withClockAndReset(clock, reset) {
        // input fifos
        val q_inputs = Seq.fill(params.numOutputs)(Module(new Queue(UInt(params.width.W), 1600)))
        // output fifo
        val q_output = Module(new Queue(UInt(params.width.W), 1600))

        val output_valid = Reg(Bool())

        val impl = Module(new FrameBufferMMIOChiselModule(params.width, params.binaryPoint, params.numOutputs))
        val impl_io = impl.io

        output_valid := q_output.io.deq.valid

        impl_io.out <> q_output.io.enq

        for (i <- 0 until params.numOutputs) {
            impl_io.in(i) <> q_inputs(i).io.deq
        }

      impl_io.clock := clock
      impl_io.reset := reset.asBool

      io.FrameBuffer_busy := impl_io.busy

      val outputRegMap = Seq(
        0x00 -> Seq(RegField.r(64, q_output.io.deq)),
        0x08 -> Seq(RegField.r(1, output_valid)))
        

        val inputRegMap = (0 until params.numOutputs).flatMap { i =>
            val base = 0x10 + i * 0x08
            Seq(
                base + 0x00 -> Seq(RegField.w(64, q_inputs(i).io.enq))
            )
        }

        node.regmap((outputRegMap ++ inputRegMap): _*)
    }
  }
}

// DOC include start: FrameBuffer lazy trait
trait CanHavePeripheryFrameBuffer { this: BaseSubsystem =>
  private val portName = "FrameBuffer"

  private val pbus = locateTLBusWrapper(PBUS)

  val FrameBuffer_busy = p(FrameBufferKey) match {
    case Some(params) => {
      val FrameBuffer = LazyModule(new FrameBufferTL(params, pbus.beatBytes)(p))
        FrameBuffer.clockNode := pbus.fixedClockNode
        pbus.coupleTo(portName) { FrameBuffer.node := TLFragmenter(pbus.beatBytes, pbus.blockBytes) := _ }

      val FrameBuffer_busy = InModuleBody {
        val busy = IO(Output(Bool())).suggestName("FrameBuffer_busy")
        busy := FrameBuffer.module.io.FrameBuffer_busy
        busy
      }
      Some(FrameBuffer_busy)
    }
    case None => None
  }

}
// DOC include end: FrameBuffer lazy trait

// DOC include start: FrameBuffer config fragment
class WithFrameBuffer(address_in: BigInt) extends Config((site, here, up) => {
  case FrameBufferKey => {
    Some(FrameBufferParams(address = address_in))
  }
})
// DOC include end: FrameBuffer config fragment
