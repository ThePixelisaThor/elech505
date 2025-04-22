package chipyard.example

import chisel3._
import chisel3.util._

import scala.language.experimental.macros

class FixedPoint(val fixed_width: Int, val binaryPoint: Int) extends Bundle {
    val raw = SInt(fixed_width.W)

    // Mux-style comparisons
    def <(that: FixedPoint): Bool = this.raw < that.raw
    def >(that: FixedPoint): Bool = this.raw > that.raw
    def >=(that: FixedPoint): Bool = this.raw >= that.raw
    def <=(that: FixedPoint): Bool = this.raw <= that.raw
    def ===(that: FixedPoint): Bool = this.raw === that.raw

    def +(that: FixedPoint): FixedPoint = {
      val res = Wire(new FixedPoint(fixed_width, binaryPoint))
      res.raw := this.raw + that.raw
      res
    }

    def -(that: FixedPoint): FixedPoint = {
      val res = Wire(new FixedPoint(fixed_width, binaryPoint))
      res.raw := this.raw - that.raw
      res
    }

    def *(that: FixedPoint): FixedPoint = {
      val res = Wire(new FixedPoint(fixed_width, binaryPoint))
      res.raw := ((this.raw * that.raw) >> binaryPoint).tail(fixed_width - binaryPoint).asSInt
      res
    }
    
    def /(that: FixedPoint): FixedPoint = {
        val res = Wire(new FixedPoint(fixed_width, binaryPoint))
        res.raw := ((this.raw << binaryPoint) / that.raw).tail(binaryPoint + 1).asSInt
        res
    } 
}

object FixedPoint {
  def apply(raw: SInt): FixedPoint = {
    val v = Wire(new FixedPoint(64, 18))
    v.raw := raw
    v
  }
}

object RaytracingUtilities {

    def fixedMin(a: FixedPoint, b: FixedPoint): FixedPoint = Mux(a < b, a, b)
    def fixedMax(a: FixedPoint, b: FixedPoint): FixedPoint = Mux(a > b, a, b)


    def fromDouble(d: Double, fixed_width: Int = 64, binaryPoint: Int = 18): FixedPoint = {
        val scaled = (d * math.pow(2, binaryPoint)).toLong
        val fixed = new FixedPoint(fixed_width, binaryPoint)
        fixed.raw := scaled.S(fixed_width.W)
        fixed
    }

    def toSigned(d: Double, fixed_width: Int = 64, binaryPoint: Int = 18): SInt = {
        val scaled = (d * math.pow(2, binaryPoint)).toLong
        scaled.S(fixed_width.W)
    }
    def dotvec(a: Vec3, b: Vec3): Vec3 = {
        val r = Wire(new Vec3(a.fixed_width, a.binaryPoint))
        r.x := a.x * b.x
        r.y := a.y * b.y
        r.z := a.z * b.z
        r
    }

    def dot(a: Vec3, b: Vec3): FixedPoint = {
        (a.x * b.x) + (a.y * b.y) + (a.z * b.z)
    }

    def cross(a: Vec3, b: Vec3): Vec3 = {
        val r = Wire(new Vec3(a.fixed_width, a.binaryPoint))
        r.x := a.y * b.z - a.z * b.y
        r.y := a.z * b.x - a.x * b.z
        r.z := a.x * b.y - a.y * b.x
        r
    }
}

class Vec3(val fixed_width: Int, val binaryPoint: Int) extends Bundle {
  val x = new FixedPoint(fixed_width, binaryPoint)
  val y = new FixedPoint(fixed_width, binaryPoint)
  val z = new FixedPoint(fixed_width, binaryPoint)

  def +(that: Vec3): Vec3 = {
    val out = Wire(new Vec3(fixed_width, binaryPoint))
    out.x := this.x + that.x
    out.y := this.y + that.y
    out.z := this.z + that.z
    out
  }

  def -(that: Vec3): Vec3 = {
    val out = Wire(new Vec3(fixed_width, binaryPoint))
    out.x := this.x - that.x
    out.y := this.y - that.y
    out.z := this.z - that.z
    out
  }
}

object Vec3 {
  def apply(x: FixedPoint, y: FixedPoint, z: FixedPoint): Vec3 = {
    val v = Wire(new Vec3(x.fixed_width, x.binaryPoint))
    v.x := x; v.y := y; v.z := z
    v
  }
}

class Triangle(val w: Int, val bp: Int) extends Bundle {
  val v0 = new Vec3(w, bp)
  val v1 = new Vec3(w, bp)
  val v2 = new Vec3(w, bp)
}