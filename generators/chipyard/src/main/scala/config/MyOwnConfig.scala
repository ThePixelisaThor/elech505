package chipyard

import org.chipsalliance.cde.config.{Config}

class MyCustomHeteroConfig extends Config(
  new chipyard.example.WithFrameBuffer(0x7000) ++
  new chipyard.example.WithBroadcaster(0x6000) ++
  new chipyard.example.WithRayAABBs(Seq(
    chipyard.example.RayAABBsParams(address = 0x4000),
    chipyard.example.RayAABBsParams(address = 0x4100)
  )) ++
  new chipyard.example.WithRayTriangles(Seq(
    chipyard.example.RayTrianglesParams(address = 0x5000),
    chipyard.example.RayTrianglesParams(address = 0x5100)
  )) ++
  new freechips.rocketchip.rocket.WithNBigCores(2) ++
  new boom.v3.common.WithNLargeBooms(1) ++
  new chipyard.config.WithSystemBusWidth(64) ++
  new chipyard.config.AbstractConfig)

class MyCustomHeteroConfig2 extends Config(
  new chipyard.example.WithFrameBuffer(0x7000) ++
  new chipyard.example.WithBroadcaster(0x6000) ++
  new chipyard.example.WithRayAABBs(Seq(
    chipyard.example.RayAABBsParams(address = 0x4000),
    chipyard.example.RayAABBsParams(address = 0x4100)
  )) ++
  new chipyard.example.WithRayTriangles(Seq(
    chipyard.example.RayTrianglesParams(address = 0x5000),
    chipyard.example.RayTrianglesParams(address = 0x5100)
  )) ++
  new freechips.rocketchip.rocket.WithNBigCores(3) ++
  new chipyard.config.WithSystemBusWidth(64) ++
  new chipyard.config.AbstractConfig)