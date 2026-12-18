from opendbc.car import Bus, CarSpecs, PlatformConfig, Platforms


class CAR(Platforms):
  HYUNDAI_I30_GD_2014 = PlatformConfig(
    [],  # private installation, no supported harness listing
    CarSpecs(wheelbase=2.650, steerRatio=15.3, centerToFrontRatio=0.4, tireStiffnessFactor=0.385),
    {Bus.pt: "hyundai_i30_2014", Bus.alt: "i30_trqi"},
  )


DBC = CAR.create_dbc_map()


class CarControllerParams:
  # Passive normalized output is fixed at zero. No actuator calibration.
  STEER_MAX = 1.
  STEER_STEP = 1
  STEER_DELTA_UP = STEER_DELTA_DOWN = 0.

  def __init__(self, CP):
    pass
