#!/usr/bin/env bash
set -euo pipefail

# Prepare a parked-test C3X checkout of integration/xnor-v1.0 without modifying xnor-dev.
# Applies tesla-host.patch and hybrid-live-firmware.patch (0.11.2 dual-copy port) and
# pins .xnor_local_patches so updated.py / launch_chffrplus.sh never overwrite them on reboot.
# Leaves Jetlink untouched/off.

REPO_URL="${REPO_URL:-https://github.com/gavrackerss/openpilot.git}"
BRANCH="${BRANCH:-integration/xnor-v1.0}"
OPENDBC_LEGACY_URL="${OPENDBC_LEGACY_URL:-https://github.com/gavrackerss/opendbc.git}"
OPENDBC_LEGACY_SHA="34ddccfefd80ad57d635a98080d3e3652766a1b1"
LFS_EXCLUDE="openpilot/selfdrive/modeld/models/big_driving_tinygrad.pkl"
TARGET="${1:-/data/openpilot-xnor-v1.0}"

if [ "$TARGET" = "/data/openpilot" ] && [ "${ALLOW_LIVE_TARGET:-0}" != "1" ]; then
  echo "Refusing to overwrite /data/openpilot directly." >&2
  echo "Use a separate directory (default: /data/openpilot-xnor-v1.0), or set ALLOW_LIVE_TARGET=1 after backing up /data/openpilot." >&2
  exit 2
fi

if [ ! -d "$TARGET/.git" ]; then
  git clone --branch "$BRANCH" --single-branch --depth 1 "$REPO_URL" "$TARGET"
fi

echo "==> Checking out submodules in $TARGET"
git -C "$TARGET" submodule update --init --depth 1

echo "==> Materializing required LFS objects (excluding unused big_driving_tinygrad.pkl)"
(cd "$TARGET" && python3 lfs.py pull --exclude="$LFS_EXCLUDE")

echo "==> Verifying critical LFS files"
python3 - "$TARGET" <<'PY'
import hashlib, pathlib, sys
root = pathlib.Path(sys.argv[1])
expected = {
  "openpilot/common/hardware/comma/updater": ("86d8e83be5e2c7a1e9a443a8bc0ddc706ea6c40a822f86aaf35fc09641082487", 41289720),
  "openpilot/selfdrive/modeld/models/driving_supercombo.onnx": ("962396e7909556af6a9c7bfb7ad6db01a8d2c8da0760379eb71efda004cb3548", 69699272),
  "openpilot/selfdrive/modeld/models/dmonitoring_model.onnx": ("107163fb8f7846310db4e4b1a2354dd9cd19ef707647463225c8049c3b5c2af0", 7844470),
}
for rel, (sha, size) in expected.items():
  p = root / rel
  data = p.read_bytes()
  assert len(data) == size, f"{rel}: expected {size} bytes, got {len(data)}"
  digest = hashlib.sha256(data).hexdigest()
  assert digest == sha, f"{rel}: sha256 mismatch ({digest} != {sha})"
updater = root / "openpilot/common/hardware/comma/updater"
assert updater.stat().st_mode & 0o111, "updater is not executable"
print("Verified updater, driving_supercombo.onnx, and dmonitoring_model.onnx")
PY

echo "==> Preparing Tesla host overlay"
if ! git -C "$TARGET/opendbc_repo" cat-file -e "${OPENDBC_LEGACY_SHA}^{commit}" 2>/dev/null; then
  git -C "$TARGET/opendbc_repo" fetch --depth=1 "$OPENDBC_LEGACY_URL" "$OPENDBC_LEGACY_SHA"
fi
if git -C "$TARGET" apply --reverse --check integration/v1/tesla-host.patch 2>/dev/null; then
  echo "tesla-host.patch already applied"
else
  rm -rf "$TARGET/opendbc_repo/opendbc/car/tesla/legacy_modules"
  git -C "$TARGET/opendbc_repo" archive "$OPENDBC_LEGACY_SHA" opendbc/car/tesla/legacy_modules | tar -xf - -C "$TARGET/opendbc_repo"
  for name in carcontroller carstate; do
    if [ ! -f "$TARGET/opendbc_repo/opendbc/car/tesla/${name}_native_v10.py" ]; then
      cp "$TARGET/opendbc_repo/opendbc/car/tesla/${name}.py" "$TARGET/opendbc_repo/opendbc/car/tesla/${name}_native_v10.py"
    fi
  done
  if git -C "$TARGET" apply --check integration/v1/tesla-host.patch 2>/dev/null; then
    git -C "$TARGET" apply integration/v1/tesla-host.patch
  else
    echo "ERROR: tesla-host.patch failed to apply cleanly!" >&2
    exit 1
  fi
fi

echo "==> Applying live dual-copy Hybrid Panda firmware overlay (0.11.2 port)"
if git -C "$TARGET" apply --check integration/v1/hybrid-live-firmware.patch 2>/dev/null; then
  git -C "$TARGET" apply integration/v1/hybrid-live-firmware.patch
  rm -f "$TARGET/panda/board/obj/panda_f4.bin.signed" "$TARGET/panda/board/obj/panda_h7.bin.signed"
elif git -C "$TARGET" apply --reverse --check integration/v1/hybrid-live-firmware.patch 2>/dev/null; then
  echo "hybrid-live-firmware.patch already applied"
else
  echo "ERROR: hybrid-live-firmware.patch failed to apply cleanly!" >&2
  exit 1
fi

touch "$TARGET/.xnor_local_patches"
rm -f "$TARGET/.overlay_init"

for name in msgq opendbc rednose teleoprtc tinygrad; do
  ln -sfn "${name}_repo/${name}" "$TARGET/${name}"
done

bash -n "$TARGET/launch_chffrplus.sh" "$TARGET/launch_openpilot.sh" "$TARGET/launch_env.sh"

cat <<EOF

Ready for parked testing at: $TARGET
- Commit: $(git -C "$TARGET" rev-parse --short HEAD) ($BRANCH)
- AGNOS target: $(bash -c "unset AGNOS_VERSION; source '$TARGET/launch_env.sh'; echo \"\$AGNOS_VERSION\"")
- Hybrid firmware: APPLIED (integration/v1/hybrid-live-firmware.patch — 0.11.2 port onto 1.0 dual-copy MPU safety; scons will rebuild and pandad will flash F4/H7 on boot)
- Jetlink: leave off/local during initial parked testing
- LFS: 244 runtime objects materialized (big_driving_tinygrad.pkl excluded)

To swap on C3X (parked only, with backup for rollback to 0.11.2 / AGNOS 19.6):
  mv /data/openpilot /data/openpilot-0.11.2-backup && mv "$TARGET" /data/openpilot && sudo reboot

To roll back to 0.11.2 (4affe3404e54, AGNOS 19.6):
  mv /data/openpilot /data/openpilot-xnor-v1.0-failed && mv /data/openpilot-0.11.2-backup /data/openpilot && sudo reboot
EOF
