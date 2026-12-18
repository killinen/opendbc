import math
import numpy as np

from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.i30.gear import Transmission
from opendbc.car.i30.parser import I30Parser
from opendbc.car.i30.values import DBC
from opendbc.car.interfaces import ButtonType, CarStateBase, GearShifter

BUTTONS = {1: ButtonType.accelCruise, 2: ButtonType.decelCruise, 3: ButtonType.gapAdjustCruise, 4: ButtonType.cancel}
PT = ("EMS1", "EMS_DCT2", "VSM2", "TCS5", "SAS1", "EMS2", "EMS6", "EMS_DCT1", "ESP2", "CLU1")
STATUS = ("TRQI_AdcStatus", "TRQI_IOStatus", "TRQI_FaultStatus", "TRQI_VoltageStatus")
OPTIONAL = ("TRQI_TorqueMapDebug", "TRQI_SafetyStatus", "TRQI_FirmwareInfo", "TRQI_UpdateInfo",
            "TRQI_UpdateCompatibility", "TRQI_BootDiagnostic")
SNR_ZERO_DIFF_MV = -95.


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.transmission = Transmission()
    self.cruise_button = 0
    self.trqi_mcu_temp_high = False

  def update(self, can_parsers):
    pt, aux = can_parsers[Bus.pt], can_parsers[Bus.alt]
    vl = pt.vl
    ret = structs.CarState()
    cluster = vl["CLU2"]
    ret.doorOpen = bool(cluster["CF_Clu_DrvDrSw"] or cluster["CF_Clu_AstDrSw"])
    ret.seatbeltUnlatched = cluster["CF_Clu_DrvSeatBeltSw"] == 1
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cluster["CF_Clu_TurnSigLh"], cluster["CF_Clu_TurnSigRh"])

    # Preserve the reference's float32 rounding before averaging and filtering.
    wheels = vl["TCS5"]
    factor = CV.KPH_TO_MS * self.CP.wheelSpeedFactor
    ws = ret.wheelSpeeds
    ws.fl, ws.fr = wheels["WHEEL_FL"] * factor, wheels["WHEEL_FR"] * factor
    ws.rl, ws.rr = wheels["WHEEL_RL"] * factor, wheels["WHEEL_RR"] * factor
    ret.vEgoRaw = (ws.fl + ws.fr + ws.rl + ws.rr) / 4.
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = ret.vEgoRaw < 0.1
    reverse = bool(cluster["CF_Clu_SwiGearR"])
    ret.gearShifter = GearShifter.reverse if reverse else GearShifter.drive
    ret.deprecated.engineRpm = vl["EMS1"]["N"]
    self.estimated_gear = self.transmission.update(ret.vEgo, ret.deprecated.engineRpm, pt.ts_nanos["EMS1"]["N"], pt.can_valid and not reverse)
    ret.deprecated.clutchPressed = self.transmission.clutch

    ret.steeringAngleDeg = vl["SAS1"]["SAS_Angle"]
    ret.steeringRateDeg = vl["SAS1"]["SAS_Speed"]
    ret.yawRate = vl["ESP2"]["YAW_RATE"]
    # Positive left. MDPS includes injected torque and cannot establish driver intervention.
    ret.steeringTorque = -vl["VSM2"]["CR_Mdps_StrTq"]
    ret.steeringTorqueEps = vl["VSM2"]["CR_Mdps_OutTq"]
    self.update_trqi(ret, aux.vl)

    ret.brakePressed = vl["EMS_DCT2"]["BRAKE_ACT"] == 2
    self.ems2_brake = vl["EMS2"]["BRAKE_ACT"]
    pedal = aux.vl["GAS_SENSOR"]
    # The reference threshold is applied after float32 serialization. Raw
    # tracks 592/304 would otherwise produce 5.000000000000002.
    mean = np.float32((pedal["INTERCEPTOR_GAS"] + pedal["INTERCEPTOR_GAS2"]) / 2.)
    ret.gasPressed = bool(mean > 5.)
    ret.deprecated.gas = vl["EMS_DCT1"]["PV_AV_CAN"]
    ret.cruiseState.available = bool(vl["EMS6"]["CRUISE_LAMP_M"])
    ret.cruiseState.enabled = bool(vl["EMS6"]["CRUISE_LAMP_S"])
    prev = self.cruise_button
    self.cruise_button = int(vl["CLU1"]["CF_Clu_CruiseSwState"])
    self.main_button = bool(vl["CLU1"]["CF_Clu_CruiseSwMain"])
    ret.buttonEvents = create_button_events(self.cruise_button, prev, BUTTONS)
    return ret

  def update_trqi(self, ret, vl):
    adc = vl["TRQI_AdcStatus"]
    ret.steeringPressed = bool(adc["SNR_Passthrough_Active"])
    self.trqi_snr_passthrough_requested = bool(adc["SNR_Passthrough_Requested"])
    self.trqi_snr_passthrough_pending = bool(adc["SNR_Passthrough_Pending"])
    voltage = vl["TRQI_VoltageStatus"]
    self.trqi_snr_diff_mv = abs((voltage["SNR1_VIN"] - voltage["SNR2_VIN"]) * 1000. - SNR_ZERO_DIFF_MV)

    fault = vl["TRQI_FaultStatus"]
    self.trqi_immediate_disengage_error = bool(fault["Immediate_Disengage_Error"])
    self.trqi_non_immediate_disengage_error = bool(fault["NonImmediate_Disengage_Error"])
    self.trqi_non_immediate_disengage_pending = bool(fault["NonImmediate_Disengage_Pending"])
    self.trqi_limit = bool(fault["Any_TRQI_Limit"])
    self.trqi_host_command_limited = bool(fault["Host_Command_Limited"])
    expired = self.trqi_non_immediate_disengage_error and not self.trqi_non_immediate_disengage_pending
    ret.steerFaultTemporary = self.trqi_immediate_disengage_error or expired

    mcu = vl["TRQI_McuStatus"]
    if not mcu["McuTemp_Valid"] or mcu["Mcu_Temperature"] <= 80:
      self.trqi_mcu_temp_high = False
    elif mcu["Mcu_Temperature"] >= 82:
      self.trqi_mcu_temp_high = True

  def get_can_parsers(self, CP):
    dbc = DBC[CP.carFingerprint]
    vehicle = [(msg, 20) for msg in PT] + [("CLU2", 10)]
    board: list[tuple[str, float]] = [(msg, 10) for msg in STATUS] + [("TRQI_McuStatus", 1), ("GAS_SENSOR", 50)]
    board.extend((msg, math.nan) for msg in OPTIONAL)
    return {Bus.pt: I30Parser(dbc[Bus.pt], vehicle, 0), Bus.alt: I30Parser(dbc[Bus.alt], board, 1)}
