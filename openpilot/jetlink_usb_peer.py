"""Live XNOR Pixel USB-NCM peer discovery with comma USB-role recovery.

The legacy discovery logic deliberately trusts only a route over usb0.  On a
direct USB-C cable Android and the comma can settle with the Pixel as the USB
host.  Android USB tethering then immediately drops because the Pixel must be
the USB device.  Before giving up on a missing usb0, request the inverse
USB-PD data-role swap on the comma (DFP/host) and give the Pixel Jetlink app's
tether-recovery loop time to expose its NCM/RNDIS gadget.
"""
from __future__ import annotations

import os
import time
from pathlib import Path

from migration.jetlink_adapters_legacy.jetlink_usb_peer import (
  LEGACY_LS2_HOST,
  USB_INTERFACE,
  UsbPeerError,
  discover_ls2_host as _discover_ls2_host,
  verify_usb_route,
)

USBPD_DATA_ROLE = Path("/sys/class/usbpd/usbpd0/current_dr")
ROLE_RECOVERY_TIMEOUT_S = 10.0
ROLE_RECOVERY_POLL_S = 0.25


def _read_data_role() -> str:
  try:
    return USBPD_DATA_ROLE.read_text().strip()
  except OSError:
    return "unknown"


def _request_comma_usb_host() -> bool:
  """Ask the far end to become the USB device, leaving the comma as DFP/host."""
  if not os.path.isfile("/AGNOS"):
    return False
  if _read_data_role() == "dfp":
    return True

  # Keep privileged USB-PD writes in Jetlink's existing root helper.  The
  # Qualcomm driver implements this as a DR_Swap and verifies the resulting
  # data role before the sysfs write succeeds.
  from jetlink.comma import root
  for attempt in range(4):
    if root.run("port", "host", timeout=root.PORT_TIMEOUT):
      return True
    if _read_data_role() == "dfp":
      return True
    if attempt != 3:
      time.sleep(0.5)
  return False


def discover_ls2_host() -> str:
  """Find the Pixel on usb0, recovering a reversed USB-C data role once."""
  try:
    return _discover_ls2_host()
  except UsbPeerError as first:
    initial = first

  if not _request_comma_usb_host():
    role = _read_data_role()
    raise UsbPeerError(
      f"{initial} USB role recovery could not make the comma host (current_dr={role})."
    ) from initial

  deadline = time.monotonic() + ROLE_RECOVERY_TIMEOUT_S
  last = initial
  while time.monotonic() < deadline:
    try:
      return _discover_ls2_host()
    except UsbPeerError as exc:
      last = exc
      time.sleep(ROLE_RECOVERY_POLL_S)

  role = _read_data_role()
  raise UsbPeerError(
    f"{last} Comma USB data role is {role}; Pixel tether/NCM did not create "
    f"{USB_INTERFACE} within {ROLE_RECOVERY_TIMEOUT_S:.0f}s."
  ) from last


__all__ = [
  "LEGACY_LS2_HOST",
  "USB_INTERFACE",
  "UsbPeerError",
  "discover_ls2_host",
  "verify_usb_route",
]
