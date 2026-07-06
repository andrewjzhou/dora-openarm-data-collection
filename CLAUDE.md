# CLAUDE.md — OpenArm data-collection setup notes

> **Maintenance rule:** update this file whenever a big change lands — new
> conventions, key config changes, hardware/firmware fixes, or dataflow
> restructuring. Small tweaks (gain tuning numbers, comments) don't need an
> entry; anything a future session would otherwise have to rediscover does.

## What this repo is (for us)

Fork of `enactic/dora-openarm-data-collection` (upstream remote: `upstream`,
our fork: `origin` = andrewjzhou/dora-openarm-data-collection). Working
branch: `dev`. Bimanual OpenArm v2 (Cell kit) + Quest VR teleop via dora-rs,
collecting data for eventual LeRobot (ACT / diffusion policy) training —
plan is to record with this Dora stack, then convert to LeRobotDataset.

## Hardware on this bench

- 2× OpenArm v2 follower arms on a PCAN-USB Pro FD (2 channels).
  **can0 = RIGHT arm, can1 = LEFT arm** (matches driver default).
- 2× Arducam wrist cameras with CELL factory serials; udev rules in
  `/etc/udev/rules.d/99-camera.rules` create `/dev/camera_wrist_right/left`.
- NO cell lifter (would need can2), NO ceiling cam, NO head-stereo cam —
  their nodes are commented out in `dataflow-vr.yaml`.
- Head camera will be an OAK-D Lite (depthai; not a V4L2 device — needs a
  custom dora node, not `opencv-video-capture`). Not integrated yet.
- Motors: J1/J2 DM8009 (gear 9), J3/J4 DM4340 (gear 40), J5–J7 + gripper
  DM4310 (gear 10). Send IDs 1–8, recv 0x11–0x18, 1M/5M CAN-FD.

## Zero convention (critical)

Motor zeros are set at the **hanging reference pose** (arms down, elbow
straight, gripper closed) — the same frame as the URDF/MuJoCo model and
the public `openarm-can-zero-position-calibration` script. Because of
this, **`joint_offsets` must be all zeros** (see configs below). The stock
driver offsets (±29°/90°/100°/19°/90°) assume a different, unpublished
factory zeroing stance; with our zeros they double-apply and the arms
lunge (elbows past the straight stop) at startup. Verified: URDF joint
limits match the calibration script's stop-return distances exactly
(J1 80.0°, J2 10.0°).

## Changes vs upstream (committed on `dev`)

- `dataflow-vr.yaml`
  - lifter / head-stereo / splitter / ceiling-camera nodes and all their
    ui+recorder wirings commented out (hardware not present)
  - both followers pass `--config openarm_cell_right.yaml` /
    `openarm_cell_left.yaml`
- `dataflow-vr-mujoco.yaml`: `DISPLAY ":1"` → `":0"` (real X display)
- `openarm_cell_right.yaml` / `openarm_cell_left.yaml` (new): per-arm
  copies of the driver's bundled `openarm_cell.yaml`
  (`.venv/.../openarm_driver/configs/`). Differences vs stock:
  1. `joint_offsets` → all zeros (see zero convention above)
  2. `control_gains` tuned: kps [140,140,140,120,52,52,52,10],
     kds [2.75,2.5,2,2,1.5,1.5,1.5,0.2]
  Every follower node MUST pass `--config`; without it the driver falls
  back to the bundled config with stock offsets → wrong motion.
- `test.py` (new): single-motor position test —
  `python3 test.py <canport> <motor_id 1-8> <target_rad>`
  (run with venv DEactivated; needs system python3's `openarm_can`).

## System-level state (not in git)

- `/etc/udev/rules.d/99-camera.rules` — wrist camera symlinks.
- `~/.local/bin/openarm-can-zero-position-calibration` — GitHub-main
  version of the calibration script (v2 mirrored-gripper handling,
  `--robot-version`), shadowing the apt 1.2.9 one in /usr/bin. Remove
  once the PPA ships ≥ the July 2026 fixes.
- CAN interfaces do NOT survive reboot/USB-replug:
  run `openarm-can-cli can_configure` (can2/can3 errors are harmless).
- Two Python worlds: dora/mujoco run in `.venv` (py3.12); the openarm CAN
  tools need SYSTEM python3.10 (`openarm_can` module) — deactivate the
  venv before running `openarm-can-zero-position-calibration` etc.

## Robot-side state (lives in motor flash)

- All motors zero-calibrated at the hanging pose. Gripper zero = closed
  (calibration script skips it for the delta math but `set_zero_all`
  still overwrites it — re-do `set_zero --id 8` with gripper held closed
  after any full calibration run).
- 2026-07: J5 (both arms) and left J6 shipped with DM4340 firmware
  parameters (gear 40) on DM4310 hardware (gear 10) → quarter-scale
  positions, 4× motion, ~16× weak. Fixed by rewriting the parameter set
  with the Damiao debug tool. All 16 motors now read correct gear ratios
  (9/9/40/40/10/10/10/10 per arm).

## Known issues / open items

- **Left J5 latched UNDER-VOLTAGE fault** (status nibble 9, senses <15 V
  while J7 on the same rail is fine). Params verified byte-identical to
  healthy J7 → physical power-path or voltage-sense problem. Next step:
  multimeter at J5's power connector vs J7's; Damiao tool shows live Vbus.
- **Left wrist ~90° yaw during teleop tracking** (not during init — so a
  commanded orientation, not a zero error). Prime suspect: quest receiver
  applies `R_FIX = Rot_z(+90°)` identically to both mirrored hands
  (`nodes/dora-openarm-vr/.../dora_openarm_quest_receiver/main.py`).
  Discriminator: if MuJoCo viewer's left gripper shows the same twist,
  it's the software path. Investigation paused mid-way.
- Right arm J1 had an undervoltage/brownout under high load historically —
  power wiring suspect, monitor its behavior under heavy teleop.
- Upstream inconsistency worth filing: `openarm_driver` stock offsets vs
  `openarm_can` calibration convention (likely related to open issue
  enactic/openarm#430).

## Debugging tricks that earned their keep

- Read a motor's live status/error nibble (byte 0 high nibble of its
  feedback frame; 1=enabled, 9=UV, A=overcurrent, B/C=overtemp):
  `candump -td can1,015:7FF -n 1 &  sleep 0.2; cansend can1 005#FFFFFFFFFFFFFFFD`
  (IDs: send 0x00N / recv 0x01N for motor N; FD = disable, harmless probe).
- `openarm-can-cli -i canX monitor --id N --duration 60000` — live
  pos/vel/torque/temps. Temps of 0 = motor not talking at all (bus down,
  wrong baud after `discover`, or power off). Monitor ENABLES motors and
  disarms on exit — never run it during a calibration.
- `discover` leaves the interface at 10 Mbps — always `can_configure`
  after it.
- `clear_error` before every calibration attempt; a latched fault makes
  the stop-seek hang forever (script has no timeout/fault detection).
- Recorded dataset qpos = driver "logical" frame = motor frame (offsets
  are zero); monitor/test.py/candump also motor frame. One frame
  everywhere now.
