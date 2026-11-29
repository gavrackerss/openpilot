import os
import operator
import platform

from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.hardware import PC, COMMA_HARDWARE
from openpilot.system.manager.process import PythonProcess, NativeProcess, DaemonProcess

WEBCAM = os.getenv("USE_WEBCAM") is not None

# XNOR SunnyPilot runtime selector. A broken/unsupported bundle must never
# suppress stock modeld. Only verified Tinygrad bundles on comma hardware
# are allowed to take modelV2 ownership.
try:
  from openpilot.sunnypilot.models.helpers import get_active_model_runner
  XNOR_MODEL_SELECTOR_AVAILABLE = True
except Exception as exc:
  XNOR_MODEL_SELECTOR_AVAILABLE = False
  print(f"XNOR_MODEL_SELECTOR: unavailable; forcing stock modeld: {exc!r}")

  def get_active_model_runner(params: Params | None = None, force_check: bool = False):
    return int(custom.ModelManagerSP.Runner.stock)

_XNOR_MODEL_SELECTOR_RUNTIME_FAILED = False


def _safe_model_runner(started: bool, params: Params) -> int:
  global _XNOR_MODEL_SELECTOR_RUNTIME_FAILED
  if not COMMA_HARDWARE or not XNOR_MODEL_SELECTOR_AVAILABLE or _XNOR_MODEL_SELECTOR_RUNTIME_FAILED:
    return int(custom.ModelManagerSP.Runner.stock)
  try:
    return int(get_active_model_runner(params, force_check=not started))
  except Exception as exc:
    _XNOR_MODEL_SELECTOR_RUNTIME_FAILED = True
    print(f"XNOR_MODEL_SELECTOR: runtime failure; forcing stock modeld for this boot: {exc!r}")
    return int(custom.ModelManagerSP.Runner.stock)


_XNOR_LS2_SESSION_STARTED = False
_XNOR_LS2_SESSION_REQUESTED = False
_XNOR_V2_SESSION_STARTED = False
_XNOR_V2_SESSION_REQUESTED = False


def _jetlink_ls2_markers_present() -> bool:
  return bool(
    COMMA_HARDWARE
    and os.path.isfile("/data/jetlink_xnor/AUTHORITY_ENABLED")
    and os.path.isfile("/data/jetlink_xnor/LS2_AUTHORITY_QUALIFIED")
    and not os.path.isfile("/data/jetlink_xnor/CTM_PARKED_TEST_ENABLED")
    and not os.path.isfile("/data/jetlink_xnor/CTM_AUTHORITY_ENABLED")
  )


def _jetlink_v2_markers_present() -> bool:
  return bool(
    COMMA_HARDWARE
    and os.path.isfile("/data/jetlink_xnor/V2_AUTHORITY_ENABLED")
    and os.path.isfile("/data/jetlink_xnor/V2_AUTHORITY_QUALIFIED")
    and not os.path.isfile("/data/jetlink_xnor/CTM_PARKED_TEST_ENABLED")
  )


def jetlink_ls2_requested(started: bool) -> bool:
  """Latch the final-0.11.1 LS2 choice for one complete on-road session."""
  global _XNOR_LS2_SESSION_STARTED, _XNOR_LS2_SESSION_REQUESTED

  if started and not _XNOR_LS2_SESSION_STARTED:
    _XNOR_LS2_SESSION_REQUESTED = _jetlink_ls2_markers_present()
    _XNOR_LS2_SESSION_STARTED = True
  elif not started:
    _XNOR_LS2_SESSION_STARTED = False
    _XNOR_LS2_SESSION_REQUESTED = False
    return _jetlink_ls2_markers_present()

  return _XNOR_LS2_SESSION_REQUESTED


def jetlink_v2_requested(started: bool) -> bool:
  """Latch the exact CTM V2 authority choice for one complete on-road session."""
  global _XNOR_V2_SESSION_STARTED, _XNOR_V2_SESSION_REQUESTED

  if started and not _XNOR_V2_SESSION_STARTED:
    _XNOR_V2_SESSION_REQUESTED = _jetlink_v2_markers_present()
    _XNOR_V2_SESSION_STARTED = True
  elif not started:
    _XNOR_V2_SESSION_STARTED = False
    _XNOR_V2_SESSION_REQUESTED = False
    return _jetlink_v2_markers_present()

  return _XNOR_V2_SESSION_REQUESTED


def jetlink_remote_requested(started: bool) -> bool:
  """Any manually qualified Pixel Jetlink authority path requires stock modeld.

  Evaluate both latches every time; do not short-circuit one session's reset
  merely because the other authority path is active.
  """
  ls2 = jetlink_ls2_requested(started)
  v2 = jetlink_v2_requested(started)
  return bool(ls2 or v2)


def is_tinygrad_model(started: bool, params: Params, CP: car.CarParams) -> bool:
  if jetlink_remote_requested(started):
    return False
  return COMMA_HARDWARE and _safe_model_runner(started, params) == int(custom.ModelManagerSP.Runner.tinygrad)


def is_stock_model(started: bool, params: Params, CP: car.CarParams) -> bool:
  # Remote Jetlink authority explicitly requires the resident stock model as
  # its live fallback. SNPE, malformed and future/unknown runner values also
  # fail closed to stock.
  return jetlink_remote_requested(started) or not is_tinygrad_model(started, params, CP)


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

def only_offroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not started


def tesla_v275_shadow(started: bool, params: Params, CP: car.CarParams) -> bool:
  """0.11.1 V275 contract: passive shadow is mutually exclusive with the live vision-speed-limit path."""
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

def not_(*fns):
  return lambda *args: operator.not_(*(fn(*args) for fn in fns))

procs = [
  DaemonProcess("manage_athenad", "openpilot.system.athena.manage_athenad", "AthenadPid"),

  NativeProcess("loggerd", "openpilot/system/loggerd", ["./loggerd"], logging),
  NativeProcess("encoderd", "openpilot/system/loggerd", ["./encoderd"], only_onroad),
  NativeProcess("stream_encoderd", "openpilot/system/loggerd", ["./encoderd", "--stream"], or_(and_(livestream, not_(iscar)), notcar)),
  PythonProcess("logmessaged", "openpilot.system.logmessaged", always_run),

  NativeProcess("camerad", "openpilot/system/camerad", ["./camerad"], or_(driverview, livestream), enabled=not WEBCAM),
  PythonProcess("webcamerad", "openpilot.system.camerad.webcam.camerad", driverview, enabled=WEBCAM),
  PythonProcess("proclogd", "openpilot.system.proclogd", only_onroad, enabled=platform.system() != "Darwin"),
  PythonProcess("journald", "openpilot.system.journald", only_onroad, platform.system() != "Darwin"),
  PythonProcess("micd", "openpilot.system.micd", iscar),
  PythonProcess("timed", "openpilot.system.timed", always_run, enabled=not PC),

  PythonProcess("modeld", "openpilot.selfdrive.modeld.modeld", and_(only_onroad, is_stock_model)),
  PythonProcess("dmonitoringmodeld", "openpilot.selfdrive.modeld.dmonitoringmodeld", driverview, enabled=(WEBCAM or not PC)),

  PythonProcess("sensord", "openpilot.system.sensord.sensord", only_onroad, enabled=not PC),
  PythonProcess("ui", "openpilot.selfdrive.ui.ui", always_run),
  PythonProcess("soundd", "openpilot.selfdrive.ui.soundd", driverview),
  PythonProcess("v275shadowd", "openpilot.selfdrive.v275_shadow_manager", tesla_v275_shadow),
  PythonProcess("locationd", "openpilot.selfdrive.locationd.locationd", only_onroad),
  NativeProcess("mapd", "selfdrive", ["./mapd"], always_run, enabled=COMMA_HARDWARE),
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
  PythonProcess("modem", "openpilot.common.hardware.comma.modem", always_run, enabled=COMMA_HARDWARE),
  PythonProcess("tombstoned", "openpilot.system.tombstoned", always_run, enabled=not PC),
  PythonProcess("updated", "openpilot.system.updated.updated", only_offroad, enabled=not PC),
  # Offroad-only catalogue/download manager. No custom model runner is started onroad.
  PythonProcess("models_manager", "openpilot.sunnypilot.models.manager", only_offroad),
  NativeProcess("modeld_tinygrad", "openpilot/sunnypilot/modeld_v2", ["./modeld"], and_(only_onroad, is_tinygrad_model), enabled=COMMA_HARDWARE),
  PythonProcess("uploader", "openpilot.system.loggerd.uploader", always_run),

  # debug procs
  NativeProcess("bridge", "openpilot/cereal/messaging", ["./bridge"], notcar),
  PythonProcess("webrtcd", "openpilot.system.webrtc.webrtcd", or_(and_(livestream, not_(iscar)), notcar)),
  PythonProcess("joystick", "openpilot.tools.joystick.joystick_control", and_(joystick, iscar)),
]

managed_processes = {p.name: p for p in procs}
