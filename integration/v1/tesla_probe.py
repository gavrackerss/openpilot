"""CI-only constructor smoke test, no Panda or CAN I/O."""
import json
import os
import tempfile
from pathlib import Path


def main():
  if os.environ.get("GITHUB_ACTIONS") != "true" or Path("/data/params").exists():
    raise RuntimeError("Requires a disposable CI host")
  if not Path("opendbc_repo/opendbc/car/tesla/carstate_native_v10.py").exists():
    raise RuntimeError("Missing 1.0 host overlay")

  # Construct real XNOR CarState, CarController, CAN parser definitions, and
  # their legacy support modules while confining persistent Params to a
  # temporary local directory. Never modify /data/params or user selection.
  from openpilot.common import params as params_module
  from opendbc.car.tesla import carcontroller, carstate
  from opendbc.car.tesla.interface import CarInterface
  from opendbc.car.tesla.values import CAR, TeslaSafetyFlags

  original_params = params_module.Params
  with tempfile.TemporaryDirectory(prefix="xnor-v10-runtime-probe-") as tmp:
    def temporary_params():
      return original_params(tmp)

    params_module.Params = temporary_params
    carcontroller.Params = temporary_params
    carstate.Params = temporary_params
    try:
      results = {}
      for model in (CAR.TESLA_MODEL_S_HW2, CAR.TESLA_MODEL_Y):
        cp = CarInterface.get_non_essential_params(model)
        if model == CAR.TESLA_MODEL_S_HW2:
          # Default config must NOT claim Hybrid authority merely because
          # openpilotLongitudinalControl is configured for the platform.
          assert all((x.safetyParam & int(TeslaSafetyFlags.OP_STALK_ENABLE)) == 0
                     for x in cp.safetyConfigs)
        ci = CarInterface(cp)
        if model == CAR.TESLA_MODEL_S_HW2:
          from steering_checks import check_legacy
          check_legacy(ci.CC)
          from interface_cycles import check_cycles
          check_cycles(ci)
        assert ci.CS is not None and ci.CC is not None
        assert ci.can_parsers and all(p.dbc_name for p in ci.can_parsers.values())
        results[str(model)] = {
          "carstate": type(ci.CS).__name__,
          "carcontroller": type(ci.CC).__name__,
          "can_parser_count": len(ci.can_parsers),
          "hybrid_owner_authorized": False,
        }
      from opendbc.car.tesla.legacy_modules import CFG_module
      from unittest.mock import Mock, patch
      store=Mock()
      store.get.return_value=None
      with patch.object(CFG_module, '_P', store):
        assert CFG_module.load_bool_param("TinklaHybridNativeAP",False) is False
        assert CFG_module.load_float_param("missing",1.)==1.
        assert CFG_module.load_str_param("missing","local")=="local"
        store.get.return_value="bad-float"
        assert CFG_module.load_float_param("bad",2.)==2.
        store.put_bool.assert_not_called()
        store.put.assert_not_called()
      print("Legacy parameter fallback reads queued no writes")
      params = temporary_params()
      for disabled in (False, True):
        for hybrid in (False, True):
          for warning in (False, True):
            for key, value in (("TinklaAutopilotDisabled", disabled), ("TinklaHybridNativeAP", hybrid),
                               ("TinklaIgnoreStockAeb", warning)):
              params.put_bool(key, value, block=True)
            expected = (disabled, hybrid and not disabled, warning)
            actual = CarInterface._hybrid_selection()
            assert actual == expected, (expected,actual)
            cp = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_S_HW2)
            assert cp.pcmCruise == (hybrid and not disabled) and cp.openpilotLongitudinalControl
            flags = 16 | 1 | (64 if hybrid or disabled else 0) | (128 if warning else 0)
            assert [c.safetyParam for c in cp.safetyConfigs] == [flags, flags | 4]
      print("All eight persistent Tesla mode and warning combinations passed on both Panda configurations")
      print(json.dumps(results, indent=2, sort_keys=True))
    finally:
      params_module.Params = original_params
      carcontroller.Params = original_params
      carstate.Params = original_params


if __name__ == "__main__":
  main()
