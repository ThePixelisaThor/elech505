package chipyard

import org.chipsalliance.cde.config.{Config}

class MyCustomHeteroConfig extends Config(
  new chipyard.example.WithGCD(useAXI4=false, useBlackBox=false) ++
  new freechips.rocketchip.rocket.WithNHugeCores(2) ++
  new boom.v3.common.WithNLargeBooms(1) ++
  new chipyard.config.WithSystemBusWidth(64) ++
  new chipyard.config.AbstractConfig)