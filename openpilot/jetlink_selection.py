"""Persistent off-road selector for mutually exclusive Jetlink authorities.

Qualification files remain release/operator safety gates. The user's runtime
choice is a Params value, so CTM V2 and LS2 can remain installed and qualified
at the same time without competing enable markers.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

PARAM = "JetlinkAuthority"
OFF = "off"
LS2 = "ls2"
CTM_V2 = "ctm_v2"
CHOICES = (OFF, LS2, CTM_V2)

LABELS = {
  OFF: "Off / local model",
  LS2: "LS2 queue4d FP16-minimal",
  CTM_V2: "CTM V2",
}

ROOT = Path("/data/jetlink_xnor")
PARKED_TEST = "CTM_PARKED_TEST_ENABLED"
QUALIFICATION = {
  LS2: "LS2_AUTHORITY_QUALIFIED",
  CTM_V2: "V2_AUTHORITY_QUALIFIED",
}


def normalize(value: object) -> str:
  if isinstance(value, bytes):
    value = value.decode("utf-8", errors="replace")
  value = str(value or "").strip().lower()
  return value if value in CHOICES else OFF


def selected(params: Any | None = None) -> str:
  if params is None:
    from openpilot.common.params import Params
    params = Params()
  return normalize(params.get(PARAM, encoding="utf-8"))


def set_selected(params: Any, choice: str) -> None:
  choice = normalize(choice)
  params.put(PARAM, choice, block=True)


def qualified(choice: str, root: Path = ROOT) -> bool:
  choice = normalize(choice)
  marker = QUALIFICATION.get(choice)
  return bool(marker and not (root / PARKED_TEST).is_file() and (root / marker).is_file())


def enabled(choice: str, params: Any | None = None, root: Path = ROOT) -> bool:
  choice = normalize(choice)
  return selected(params) == choice and qualified(choice, root)
