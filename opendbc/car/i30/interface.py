from opendbc.car import get_safety_config, structs
from opendbc.car.i30.carstate import CarState
from opendbc.car.interfaces import CarControllerBase, CarInterfaceBase


class PassiveController(CarControllerBase):
  def update(self, CC, CS, now_nanos):
    return structs.CarControl.Actuators(), []


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = PassiveController

  @staticmethod
  def _get_params(ret, candidate, fingerprint, car_fw, alpha_long, is_release, docs):
    ret.brand = "i30"
    ret.dashcamOnly = True
    ret.passive = True
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]
    ret.transmissionType = structs.CarParams.TransmissionType.manual
    ret.radarUnavailable = True
    ret.autoResumeSng = False
    ret.openpilotLongitudinalControl = False
    ret.pcmCruise = True  # observe stock lamps, no button enable
    # Inert dashcam tuning, as on MOCK.
    ret.lateralTuning.pid.kpBP = [0.]
    ret.lateralTuning.pid.kpV = [0.]
    ret.lateralTuning.pid.kiBP = [0.]
    ret.lateralTuning.pid.kiV = [0.]
    return ret
