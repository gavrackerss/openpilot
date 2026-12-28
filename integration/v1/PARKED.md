# Parked integration build

Use a separate Linux build workspace with uv, Git, tar, Python 3.12 and GCC with UBSan. Keep the active car checkout unchanged. From the integration branch root run

```sh
uv venv --python 3.12 .bench-venv
uv pip install --python .bench-venv/bin/python scons==4.11.1 comma-deps-gcc-arm-none-eabi==13.2.1.post103
. .bench-venv/bin/activate
git submodule update --init --depth 1
git -C opendbc_repo fetch --depth=1 https://github.com/gavrackerss/opendbc.git 34ddccfefd80ad57d635a98080d3e3652766a1b1
python3 lfs.py pull --exclude='openpilot/selfdrive/modeld/models/big_driving_tinygrad.pkl'
python3 -B integration/v1/assemble_parked.py --exclude-big-model ../xnor-1.0-bench
```

The installer builds from HEAD, including the exact pinned dependencies and both overlays. It validates the assembled code before publishing a new directory. BENCH.json records revisions, file hashes and outstanding LFS pointers. With `lfs.py pull` run first and `--exclude-big-model`, all 244 runtime LFS objects are materialized (including the aarch64 `openpilot/common/hardware/comma/updater`, Scarab `driving_supercombo.onnx`, `dmonitoring_model.onnx`, and UI assets) while leaving the unused 765 MB `big_driving_tinygrad.pkl` pointer excluded. The assembler cross-compiles both debug firmware targets in temporary storage, records their sizes, then discards them. Both launch scripts exit with code 78. This is a bench source installation only. Do not deploy it as /data/openpilot, run manager, or flash its firmware. The production target requires AGNOS 20.8 and a verified rollback path.

## Control changes

- Missing or invalid CAN status, timeout, gas, braking, regen, stock AEB or stock LKAS withdraw the hybrid V229 request on both host buses. An ownership transition is sent even between template updates. This does not acknowledge delivery at either MCU.
- An invalid sequence ends a steering hold. A new valid host request and a correctly sequenced idle carrier are required to select again. Native commands are never rewritten by the observer.
- In paired replay, the next host request revokes a pending selection from the previous send at its own timestamp. Ties with a late carrier are conservative. Do not infer simultaneous physical actuation from these results.

## Evidence boundaries

The earlier e30426c130 C3X Stage 3A partial scan reported 112 segments, 24,428 active longitudinal frames, 2,183 active standstill frames, four release edges and no eligible local turn geometry. Stage 3B passed synthetic compiled MPC scenes on that build. Those are baseline observations only. No new Pixel tests are needed for this bench assembly.

The selector remains an observer. Real handback while native steering is active and independent MCU timing under delayed or dropped requests remain unverified. The normal release register stays in force.

## Device rollback source rehearsal

The historical CI fixture predates the steering limits in the installed 0.11.2 dependency. To check the actual source baseline without moving any branch, run in the build workspace

```sh
git fetch --depth=1 origin 4affe3404e54756b73273c7a58545224c98ef0fe
git -C opendbc_repo fetch --depth=1 https://github.com/gavrackerss/opendbc.git fb31af2176e7d71f75b4a3db128c72667d6792c4
git -C panda fetch --depth=1 https://github.com/gavrackerss/panda.git d2900687ae9d984acd1ec2ef023677907536fe45
python3 integration/v1/rollback_rehearsal.py 4affe3404e54756b73273c7a58545224c98ef0fe
```

This validates source restoration, not OS rollback or a firmware recovery.

## C3X parked-test install (keeps `xnor-dev` at `4affe3404e54`)

Do **not** deploy `../xnor-1.0-bench` over `/data/openpilot` (its launch scripts exit `78`). To prepare a runnable parked-test checkout on the C3X with required LFS assets materialized, `tesla-host.patch` applied, pinned XNOR `opendbc/safety` and `panda` firmware untouched, and Jetlink left off/local:

```sh
curl -fsSL https://raw.githubusercontent.com/gavrackerss/openpilot/integration/xnor-v1.0/integration/v1/install_c3x_parked.sh | bash
```

Or from an existing checkout of `integration/xnor-v1.0`:

```sh
./integration/v1/install_c3x_parked.sh /data/openpilot-xnor-v1.0
```

The script verifies SHA-256 digests for `updater`, `driving_supercombo.onnx`, and `dmonitoring_model.onnx`, refuses to overwrite `/data/openpilot` directly unless `ALLOW_LIVE_TARGET=1`, and prints the exact backup/swap and rollback commands to `0.11.2` / AGNOS `19.6`. [launch_chffrplus.sh](../../launch_chffrplus.sh) also checks those three files on boot and runs `lfs.py pull --exclude='openpilot/selfdrive/modeld/models/big_driving_tinygrad.pkl'` automatically if any remain as LFS pointers before AGNOS `20.8` updates or manager builds.
