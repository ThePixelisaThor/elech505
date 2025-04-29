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

// DOC include start: RayTriangle params
case class RayTriangleParams(
  address: BigInt, //  0x5000
  width: Int = 64,
  binaryPoint: Int = 18)
// DOC include end: RayTriangle params

// DOC include start: RayTriangle key
case object RayTriangleKey extends Field[Option[RayTriangleParams]](None)
// DOC include end: RayTriangle key

class RayTriangleIO(val fixed_width: Int, val binaryPoint: Int) extends Bundle {
  val clock = Input(Clock())
  val reset = Input(Bool())

  val origin = Input(new Vec3(fixed_width, binaryPoint))
  val dir    = Input(new Vec3(fixed_width, binaryPoint))
  val tri = Input(new Triangle(fixed_width, binaryPoint))
  val hit = Output(Bool())
  val tOut = Output(new FixedPoint(fixed_width, binaryPoint))

  val busy   = Output(Bool())
}

class RayTriangleTopIO extends Bundle {
  val RayTriangle_busy = Output(Bool())
}

trait HasRayTriangleTopIO {
  def io: RayTriangleTopIO
}

// DOC include start: RayTriangle chisel
class RayTriangleMMIOChiselModule(val w: Int, val bp: Int) extends Module {
  // combinatorial module
  val io = IO(new RayTriangleIO(w, bp))

val ONE = Wire(new FixedPoint(w, bp))
    ONE.raw := toSigned(1)

    val ZERO = Wire(new FixedPoint(w, bp))
    ZERO.raw := toSigned(0)

    val EPSILON = Wire(new FixedPoint(w, bp))
    EPSILON.raw := toSigned(0.0001)

  val edge1 = io.tri.v1 - io.tri.v0
  val edge2 = io.tri.v2 - io.tri.v0
    
  val h = cross(io.dir, edge2)
  val a = dot(edge1, h)
  val absA = Mux(a < ZERO, ZERO-a, a)

  val a_small = absA < EPSILON
  val f = Mux(a_small, ZERO, ONE / a)

  val s = io.origin - io.tri.v0
  val u = f * dot(s, h)
  val u_out_of_bounds = (u < ZERO) || (u > ONE)

  val q = cross(s, edge1)
  val v = f * dot(io.dir, q)
  val v_out_of_bounds = (v < ZERO) || (u + v > ONE)

  val t = f * dot(edge2, q)
  val hit_cond = !a_small && !u_out_of_bounds && !v_out_of_bounds && (t > EPSILON)

  io.hit := hit_cond
  io.tOut := Mux(hit_cond, t, ZERO)
  io.busy := false.B // in chisel 3.4 there is no need for the .B
}
// DOC include end: RayTriangle chisel

// DOC include start: RayTriangle router
class RayTriangleTL(params: RayTriangleParams, beatBytes: Int)(implicit p: Parameters) extends ClockSinkDomain(ClockSinkParameters())(p) {
  val device = new SimpleDevice("RayTriangle", Seq("ucbbar,RayTriangle")) 
  val node = TLRegisterNode(Seq(AddressSet(params.address, 0x0FF)), device, "reg/control", beatBytes=beatBytes)

  override lazy val module = new RayTriangleImpl
  class RayTriangleImpl extends Impl with HasRayTriangleTopIO {
    val io = IO(new RayTriangleTopIO)
    withClockAndReset(clock, reset) {
      val originX = Reg(UInt(params.width.W))
      val originY = Reg(UInt(params.width.W))
      val originZ = Reg(UInt(params.width.W))

      val dirX = Reg(UInt(params.width.W))
      val dirY = Reg(UInt(params.width.W))
      val dirZ = Reg(UInt(params.width.W))

      val triangleV0X = Reg(UInt(params.width.W))
      val triangleV0Y = Reg(UInt(params.width.W))
      val triangleV0Z = Reg(UInt(params.width.W))

      val triangleV1X = Reg(UInt(params.width.W))
      val triangleV1Y = Reg(UInt(params.width.W))
      val triangleV1Z = Reg(UInt(params.width.W))

      val triangleV2X = Reg(UInt(params.width.W))
      val triangleV2Y = Reg(UInt(params.width.W))
      val triangleV2Z = Reg(UInt(params.width.W))
      
      val hit = Reg(Bool())
      val tOut = Reg(UInt(params.width.W))

      val impl = Module(new RayTriangleMMIOChiselModule(params.width, params.binaryPoint))
      val impl_io = impl.io

      impl_io.clock := clock
      impl_io.reset := reset.asBool

      impl_io.origin.x.raw := originX.asSInt
      impl_io.origin.y.raw := originY.asSInt
      impl_io.origin.z.raw := originZ.asSInt

      impl_io.dir.x.raw := dirX.asSInt
      impl_io.dir.y.raw := dirY.asSInt
      impl_io.dir.z.raw := dirZ.asSInt
    
      impl_io.tri.v0.x.raw := triangleV0X.asSInt
      impl_io.tri.v0.y.raw := triangleV0Y.asSInt
      impl_io.tri.v0.z.raw := triangleV0Z.asSInt

      impl_io.tri.v1.x.raw := triangleV1X.asSInt
      impl_io.tri.v1.y.raw := triangleV1Y.asSInt
      impl_io.tri.v1.z.raw := triangleV1Z.asSInt

      impl_io.tri.v2.x.raw := triangleV2X.asSInt
      impl_io.tri.v2.y.raw := triangleV2Y.asSInt
      impl_io.tri.v2.z.raw := triangleV2Z.asSInt

      io.RayTriangle_busy := impl_io.busy
      hit := impl_io.hit
      tOut := impl_io.tOut.raw.asUInt

      node.regmap(
        0x00 -> Seq(RegField.w(params.width, originX)),
        0x08 -> Seq(RegField.w(params.width, originY)),
        0x10 -> Seq(RegField.w(params.width, originZ)),
        0x18 -> Seq(RegField.w(params.width, dirX)),
        0x20 -> Seq(RegField.w(params.width, dirY)),
        0x28 -> Seq(RegField.w(params.width, dirZ)),
        0x30 -> Seq(RegField.w(params.width, triangleV0X)),
        0x38 -> Seq(RegField.w(params.width, triangleV0Y)),
        0x40 -> Seq(RegField.w(params.width, triangleV0Z)),
        0x48 -> Seq(RegField.w(params.width, triangleV1X)),
        0x50 -> Seq(RegField.w(params.width, triangleV1Y)),
        0x58 -> Seq(RegField.w(params.width, triangleV1Z)),
        0x60 -> Seq(RegField.w(params.width, triangleV2X)),
        0x68 -> Seq(RegField.w(params.width, triangleV2Y)),
        0x70 -> Seq(RegField.w(params.width, triangleV2Z)),
        0x78 -> Seq(RegField.r(1, hit)),
        0x80 -> Seq(RegField.r(params.width, tOut)))
      }
  }
}

// DOC include start: RayTriangle lazy trait
trait CanHavePeripheryRayTriangle { this: BaseSubsystem =>
  private val portName = "RayTriangle"

  private val pbus = locateTLBusWrapper(PBUS)

  val RayTriangle_busy = p(RayTriangleKey) match {
    case Some(params) => {
      val RayTriangle = LazyModule(new RayTriangleTL(params, pbus.beatBytes)(p))
        RayTriangle.clockNode := pbus.fixedClockNode
        pbus.coupleTo(portName) { RayTriangle.node := TLFragmenter(pbus.beatBytes, pbus.blockBytes) := _ }

      val RayTriangle_busy = InModuleBody {
        val busy = IO(Output(Bool())).suggestName("RayTriangle_busy")
        busy := RayTriangle.module.io.RayTriangle_busy
        busy
      }
      Some(RayTriangle_busy)
    }
    case None => None
  }

}
// DOC include end: RayTriangle lazy trait

// DOC include start: RayTriangle config fragment
class WithRayTriangle(address_in: BigInt) extends Config((site, here, up) => {
  case RayTriangleKey => {
    Some(RayTriangleParams(address = address_in))
  }
})
// DOC include end: RayTriangle config fragment
