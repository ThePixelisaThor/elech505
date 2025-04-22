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

import chipyard.example.RaytracingUtilities._

// DOC include start: RayAABB params
case class RayAABBParams(
  address: BigInt = 0x4000,
  width: Int = 64,
  binaryPoint: Int = 18)
// DOC include end: RayAABB params

// DOC include start: RayAABB key
case object RayAABBKey extends Field[Option[RayAABBParams]](None)
// DOC include end: RayAABB key

class RayAABBIO(val fixed_width: Int, val binaryPoint: Int) extends Bundle {
  val clock = Input(Clock())
  val reset = Input(Bool())

  val origin = Input(new Vec3(fixed_width, binaryPoint))
  val dir    = Input(new Vec3(fixed_width, binaryPoint))
  val min    = Input(new Vec3(fixed_width, binaryPoint))
  val max    = Input(new Vec3(fixed_width, binaryPoint))
  val hit    = Output(Bool()) // true or false, but hopefully I can read it in c

  val busy   = Output(Bool())
}

class RayAABBTopIO extends Bundle {
  val RayAABB_busy = Output(Bool())
}

trait HasRayAABBTopIO {
  def io: RayAABBTopIO
}

// DOC include start: RayAABB chisel
class RayAABBMMIOChiselModule(val fixed_width: Int, val binaryPoint: Int) extends Module {
  // combinatorial module
  val io = IO(new RayAABBIO(fixed_width, binaryPoint))

  val originX = io.origin.x.raw
  val originY = io.origin.y.raw
  val originZ = io.origin.z.raw

  val one = Wire(new FixedPoint(fixed_width, binaryPoint))
    one.raw := toSigned(1)

    val zero = Wire(new FixedPoint(fixed_width, binaryPoint))
    zero.raw := toSigned(0)

    val epsilon = Wire(new FixedPoint(fixed_width, binaryPoint))
    epsilon.raw := toSigned(0.0001)

    val inv_dir = Wire(new Vec3(fixed_width, binaryPoint))

    inv_dir.x := one / (epsilon + io.dir.x)
    inv_dir.y := one / (epsilon + io.dir.y)
    inv_dir.z := one / (epsilon + io.dir.z)

    val tmin = dotvec((io.min - io.origin), inv_dir)
    val tmax = dotvec((io.max - io.origin), inv_dir)

    val t1x = fixedMin(tmin.x, tmax.x)
    val t2x = fixedMax(tmin.x, tmax.x)
    val t1y = fixedMin(tmin.y, tmax.y)
    val t2y = fixedMax(tmin.y, tmax.y)
    val t1z = fixedMin(tmin.z, tmax.z)
    val t2z = fixedMax(tmin.z, tmax.z)

    val t_near = fixedMax(fixedMax(t1x, t1y), t1z)
    val t_far  = fixedMin(fixedMin(t2x, t2y), t2z)

    io.hit := (t_far >= t_near) && (t_far >= zero)
    io.busy := false.B // in chisel 3.4 there is no need for the .B
}
// DOC include end: RayAABB chisel

// DOC include start: RayAABB router
class RayAABBTL(params: RayAABBParams, beatBytes: Int)(implicit p: Parameters) extends ClockSinkDomain(ClockSinkParameters())(p) {
  val device = new SimpleDevice("RayAABB", Seq("ucbbar,RayAABB")) 
  val node = TLRegisterNode(Seq(AddressSet(params.address, 4096-1)), device, "reg/control", beatBytes=beatBytes)

  override lazy val module = new RayAABBImpl
  class RayAABBImpl extends Impl with HasRayAABBTopIO {
    val io = IO(new RayAABBTopIO)
    withClockAndReset(clock, reset) {
      val originX = Reg(UInt(params.width.W))
      val originY = Reg(UInt(params.width.W))
      val originZ = Reg(UInt(params.width.W))

      val dirX = Reg(UInt(params.width.W))
      val dirY = Reg(UInt(params.width.W))
      val dirZ = Reg(UInt(params.width.W))

      val minX = Reg(UInt(params.width.W))
      val minY = Reg(UInt(params.width.W))
      val minZ = Reg(UInt(params.width.W))

      val maxX = Reg(UInt(params.width.W))
      val maxY = Reg(UInt(params.width.W))
      val maxZ = Reg(UInt(params.width.W))
      
      val hit = Reg(Bool())

      val impl = Module(new RayAABBMMIOChiselModule(params.width, params.binaryPoint))
      val impl_io = impl.io

      impl_io.clock := clock
      impl_io.reset := reset.asBool

      impl_io.origin.x.raw := originX.asSInt
      impl_io.origin.y.raw := originY.asSInt
      impl_io.origin.z.raw := originZ.asSInt

      impl_io.dir.x.raw := dirX.asSInt
      impl_io.dir.y.raw := dirY.asSInt
      impl_io.dir.z.raw := dirZ.asSInt

      impl_io.min.x.raw := minX.asSInt
      impl_io.min.y.raw := minY.asSInt
      impl_io.min.z.raw := minZ.asSInt

      impl_io.max.x.raw := maxX.asSInt
      impl_io.max.y.raw := maxY.asSInt
      impl_io.max.z.raw := maxZ.asSInt

      io.RayAABB_busy := impl_io.busy
      hit := impl_io.hit

      node.regmap(
        0x00 -> Seq(RegField.w(params.width, originX)),
        0x08 -> Seq(RegField.w(params.width, originY)),
        0x10 -> Seq(RegField.w(params.width, originZ)),
        0x18 -> Seq(RegField.w(params.width, dirX)),
        0x20 -> Seq(RegField.w(params.width, dirY)),
        0x28 -> Seq(RegField.w(params.width, dirZ)),
        0x30 -> Seq(RegField.w(params.width, minX)),
        0x38 -> Seq(RegField.w(params.width, minY)),
        0x40 -> Seq(RegField.w(params.width, minZ)),
        0x48 -> Seq(RegField.w(params.width, maxX)),
        0x50 -> Seq(RegField.w(params.width, maxY)),
        0x58 -> Seq(RegField.w(params.width, maxZ)),
        0x60 -> Seq(RegField.r(1, hit)))
      }
  }
}

// DOC include start: RayAABB lazy trait
trait CanHavePeripheryRayAABB { this: BaseSubsystem =>
  private val portName = "RayAABB"

  private val pbus = locateTLBusWrapper(PBUS)

  val RayAABB_busy = p(RayAABBKey) match {
    case Some(params) => {
      val RayAABB = LazyModule(new RayAABBTL(params, pbus.beatBytes)(p))
        RayAABB.clockNode := pbus.fixedClockNode
        pbus.coupleTo(portName) { RayAABB.node := TLFragmenter(pbus.beatBytes, pbus.blockBytes) := _ }

      val RayAABB_busy = InModuleBody {
        val busy = IO(Output(Bool())).suggestName("RayAABB_busy")
        busy := RayAABB.module.io.RayAABB_busy
        busy
      }
      Some(RayAABB_busy)
    }
    case None => None
  }

}
// DOC include end: RayAABB lazy trait

// DOC include start: RayAABB config fragment
class WithRayAABB() extends Config((site, here, up) => {
  case RayAABBKey => {
    Some(RayAABBParams())
  }
})
// DOC include end: RayAABB config fragment
