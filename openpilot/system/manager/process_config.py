import os
import operator
import platform

from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.jetlink_selection import OFF, selected
from openpilot.common.hardware import PC, COMMA_HARDWARE
from openpilot.system.manager.process import PythonProcess, NativeProcess, DaemonProcess

WEBCAM = os.getenv("USE_WEBCAM") is not None

# Populate only after offline qualification on this build. A cached 0.11.2
# selection or a user-editable Params flag cannot qualify a runner.
_QUALIFIED_V10_BUNDLES: frozenset[str] = frozenset()
_requested_jetlink = None
_use_sunny = False


def verified_sunny_bundle(params: Params) -> bool:
  if not _QUALIFIED_V10_BUNDLES:
    return False
  import hashlib
  import json
  from openpilot.cereal import custom
  from openpilot.sunnypilot.models.helpers import get_active_model_runner

  raw = params.get("ModelManager_ActiveBundle")
  bundle = json.loads(raw) if isinstance(raw, bytes) else raw
  if not isinstance(bundle, dict) or not bundle:
    return False
  encoded = json.dumps(bundle, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
  if hashlib.sha256(encoded).hexdigest() not in _QUALIFIED_V10_BUNDLES:
    return False
  runner = get_active_model_runner(params, force_check=True)
  return runner == int(custom.ModelManagerSP.Runner.tinygrad) and params.get("ModelManager_ActiveBundle") == raw


def sunny_model_session(started: bool, params: Params, CP: car.CarParams) -> bool:
  global _requested_jetlink, _use_sunny
  if not started:
    _requested_jetlink, _use_sunny = None, False
  elif _requested_jetlink is None:
    try:
      _requested_jetlink = selected(params)
      _use_sunny = COMMA_HARDWARE and _requested_jetlink == OFF and verified_sunny_bundle(params)
    except Exception as exc:
      print(f"Using native model after runner selection error {exc!r}")
      _requested_jetlink, _use_sunny = OFF, False
    if _requested_jetlink != OFF:
      print(f"Jetlink {_requested_jetlink} saved for offline evaluation. Running native 1.0 modeld.")
  return _use_sunny


def native_model_session(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not sunny_model_session(started, params, CP) and started


def driverview(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started or params.get_bool("IsDriverViewEnabled")

def notcar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and CP.notCar

def iscar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not CP.notCar

def logging(started: bool, params: Params, CP: car.CarParams) -> bool:
  run = (not CP.notCar) or not params.get_bool("DisableLogging")
  return started and run

def ublox_available() -> bool:
  return os.path.exists('/dev/ttyHS0') and not os.path.exists('/persist/comma/use-quectel-gps')

def ublox(started: bool, params: Params, CP: car.CarParams) -> bool:
  use_ublox = ublox_available()
  if use_ublox != params.get_bool("UbloxAvailable"):
    params.put_bool("UbloxAvailable", use_ublox, block=True)
  return started and use_ublox

def joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("JoystickDebugMode")

def not_joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("JoystickDebugMode")

def long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LongitudinalManeuverMode")

def lat_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LateralManeuverMode")

def not_long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("LongitudinalManeuverMode")

def qcomgps(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not ublox_available()

def always_run(started: bool, params: Params, CP: car.CarParams) -> bool:
  return True

def only_onroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started

def navigation(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("NavigationEnabled")

def only_offroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not started


def tesla_v275_shadow(started: bool, params: Params, CP: car.CarParams) -> bool:
  """Retain the historical disabled-detector preference and explicit passive shadow marker."""
  try:
    return bool(started and getattr(CP, "brand", "") == "tesla" and
                not params.get_bool("VisionSpeedLimitDetection") and
                os.path.isfile("/data/V275_Shadow/ENABLED"))
  except Exception:
    return False


def livestream(started: bool, params: Params, CP: car.CarParams) -> bool:
  return params.get_bool("IsLiveStreaming")

def or_(*fns):
  return lambda *args: operator.or_(*(fn(*args) for fn in fns))

def and_(*fns):
  return lambda *args: operator.and_(*(fn(*args) for fn in fns))

procs = [
  DaemonProcess("manage_athenad", "openpilot.system.athena.manage_athenad", "AthenadPid", always_run),

  NativeProcess("loggerd", "openpilot/system/loggerd", ["./loggerd"], logging),
  NativeProcess("encoderd", "openpilot/system/loggerd", ["./encoderd"], only_onroad),
  NativeProcess("stream_encoderd", "openpilot/system/loggerd", ["./encoderd", "--stream"], or_(livestream, notcar)),
  PythonProcess("logmessaged", "openpilot.system.logmessaged", always_run),

  NativeProcess("camerad", "openpilot/system/camerad", ["./camerad"], or_(driverview, livestream), enabled=not WEBCAM),
  PythonProcess("webcamerad", "openpilot.system.camerad.webcam.camerad", driverview, enabled=WEBCAM),
  PythonProcess("proclogd", "openpilot.system.proclogd", only_onroad, enabled=platform.system() != "Darwin"),
  PythonProcess("journald", "openpilot.system.journald", only_onroad, platform.system() != "Darwin"),
  PythonProcess("micd", "openpilot.system.micd", iscar),
  PythonProcess("timed", "openpilot.system.timed", always_run, enabled=not PC),

  NativeProcess("modeld_tinygrad", "openpilot/sunnypilot/modeld_v2", ["./modeld"], sunny_model_session, enabled=COMMA_HARDWARE),
  PythonProcess("modeld", "openpilot.selfdrive.modeld.modeld", native_model_session),
  PythonProcess("navd", "openpilot.selfdrive.navigation.navd", navigation),
  PythonProcess("mapsd", "openpilot.selfdrive.navigation.mapsd", navigation),
  PythonProcess("dmonitoringmodeld", "openpilot.selfdrive.modeld.dmonitoringmodeld", driverview, enabled=(WEBCAM or not PC)),

  PythonProcess("sensord", "openpilot.system.sensord.sensord", only_onroad, enabled=not PC),
  PythonProcess("ui", "openpilot.selfdrive.ui.ui", always_run),
  PythonProcess("soundd", "openpilot.selfdrive.ui.soundd", driverview),
  PythonProcess("v275shadowd", "openpilot.selfdrive.v275_shadow_manager", tesla_v275_shadow),
  PythonProcess("locationd", "openpilot.selfdrive.locationd.locationd", only_onroad),
  NativeProcess("mapd", "selfdrive", ["./mapd", "--msgq-queue-size", "25"], always_run, enabled=COMMA_HARDWARE),
  NativeProcess("_pandad", "openpilot/selfdrive/pandad", ["./pandad"], always_run, enabled=False),
  PythonProcess("calibrationd", "openpilot.selfdrive.locationd.calibrationd", only_onroad),
  PythonProcess("torqued", "openpilot.selfdrive.locationd.torqued", only_onroad),
  PythonProcess("controlsd", "openpilot.selfdrive.controls.controlsd", and_(not_joystick, iscar)),
  PythonProcess("joystickd", "openpilot.tools.joystick.joystickd", or_(joystick, notcar)),
  PythonProcess("selfdrived", "openpilot.selfdrive.selfdrived.selfdrived", only_onroad),
  PythonProcess("card", "openpilot.selfdrive.car.card", only_onroad),
  PythonProcess("deleter", "openpilot.system.loggerd.deleter", always_run),
  PythonProcess("dmonitoringd", "openpilot.selfdrive.monitoring.dmonitoringd", driverview, enabled=(WEBCAM or not PC)),
  PythonProcess("qcomgpsd", "openpilot.system.qcomgpsd.qcomgpsd", qcomgps, enabled=COMMA_HARDWARE),
  PythonProcess("pandad", "openpilot.selfdrive.pandad.pandad", always_run),
  PythonProcess("paramsd", "openpilot.selfdrive.locationd.paramsd", only_onroad),
  PythonProcess("lagd", "openpilot.selfdrive.locationd.lagd", only_onroad),
  PythonProcess("ubloxd", "openpilot.system.ubloxd.ubloxd", ublox, enabled=COMMA_HARDWARE),
  PythonProcess("pigeond", "openpilot.system.ubloxd.pigeond", ublox, enabled=COMMA_HARDWARE),
  PythonProcess("plannerd", "openpilot.selfdrive.controls.plannerd", not_long_maneuver),
  PythonProcess("maneuversd", "openpilot.tools.longitudinal_maneuvers.maneuversd", long_maneuver),
  PythonProcess("lateral_maneuversd", "openpilot.tools.lateral_maneuvers.lateral_maneuversd", lat_maneuver),
  PythonProcess("radard", "openpilot.selfdrive.controls.radard", only_onroad),
  PythonProcess("hardwared", "openpilot.system.hardware.hardwared", always_run),
  PythonProcess("tombstoned", "openpilot.system.tombstoned", always_run, enabled=not PC),
  PythonProcess("updated", "openpilot.system.updated.updated", only_offroad, enabled=not PC),
  # Offroad-only catalogue/download manager. No custom model runner is started onroad.
  PythonProcess("models_manager", "openpilot.sunnypilot.models.manager", only_offroad),
  PythonProcess("uploader", "openpilot.system.loggerd.uploader", always_run),

  # debug procs
  PythonProcess("webrtcd", "openpilot.system.webrtc.webrtcd", or_(livestream, notcar)),
  PythonProcess("joystick", "openpilot.tools.joystick.joystick_control", and_(joystick, iscar)),
]

managed_processes = {p.name: p for p in procs}
