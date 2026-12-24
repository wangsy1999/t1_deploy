# Source provenance

Height-map simulation: `apps/height_map/models/actor.onnx` is exported from
`/home/wsy/rl/InstinctLab/logs/instinct_rl/t1_parkour_height_map/20261116_105430_heightmap_no_shoe/model_30000.pt`
(iteration 30000). The original `EncoderMoEActorCritic` implementation strictly
loads the checkpoint and exports the height encoder plus actor, excluding critic
and training-only heads. SHA256 values and numerical comparison are recorded in
`apps/height_map/config/export_metadata.json`. The source project license is
retained at `apps/height_map/LICENSE.InstinctLab`. Runtime parameters come from
the saved `params/env.yaml`; waist mapping follows the existing Parkour asset
conversion. Inference runs in the existing C++ controller, with a simulation-only
guard before DDS initialization and terrain observations from the shared simulator.
See `docs/HEIGHT_MAP.md` for validation and differences from training physics.

Parkour inference is additionally adapted from the local checkout of
`https://github.com/wangsy1999/booster_mujoco`: `example/cpp/t1_parkour_policy.h`,
`example/parkour/g1.json`, and `exported/t1_parkour/`, at commit
`7c6642f89e25f72dd7de3cf7683f166bce943fef`.
The original BSD project license is retained. Network/config details and SHA256
values are recorded in [docs/PARKOUR.md](docs/PARKOUR.md).
No MuJoCo simulator, XML or mesh assets are copied into this repository.

Extracted from the working tree of `wangsy1999/booster_mujoco`, based on commit `7c6642f89e25f72dd7de3cf7683f166bce943fef`.
The source includes subsequent local DreamWaQ hardware deployment changes.
This is an independent source tree; no submodule, symlink or parent repository is required.
The original repository LICENSE is retained. Booster Robotics SDK and ONNX Runtime are external dependencies.

The web monitor was synchronized from the tested robot deployment on 2026-10-19.
It originates from `simulate_python/joint_monitor.py` and
`simulate_python/web/joint_monitor.html` in the same `booster_mujoco` commit above,
with the onboard domain-0, dry-run telemetry and Chinese UI changes retained.
In this repository it lives in `apps/monitor/joint_monitor.py` and
`apps/monitor/static/joint_monitor.html`; only the static-resource path was adjusted.
`apps/monitor/monitor.sh` replaces the robot-specific absolute-path launcher with a
relocatable source/install launcher. Python SDK and CycloneDDS are external dependencies.

Model: `apps/dwaq/models/policy.onnx`
SHA256: `e0c62db6c5c1133b45e669720793c3d41e8453b799ce0a21860239606a487b82`

Configuration: `apps/dwaq/config/t1_locomotion.json`
Original SHA256: `09f7c133dc5e043aed7572d545e51f12dadf59cd11bcafa338e452c890db0c59`
Current SHA256: `8b50ebd6e11538fadd5b65eddc07a4e2b257ddb9f90f900025cf0d71af4820fd`
The current model is copied from
`/home/wsy/rl/lab3/logs/rsl_rl/t1_dwaq/2026-12-23_20-48-14/exported/policy.onnx`
(task `Booster-T1-21dof-DreamWaQ`, 21-DOF fixed-head policy with `[1,72] + [1,360] -> [1,21]`).
Deployment parameters are aligned with this run's `params/env.yaml` and `params/agent.yaml`:
five whole observation frames ordered oldest to newest (`history_order: time`),
21-joint PhysX BFS `joint_ids_map` onto Booster T1 23DOF DDS motors (`2..22`) with head joints
(`0..1`) held at `0.0` rad, matching `init_state.joint_pos`, actuator PD gains (`stiffness`/`damping`),
raw action clipping at 100 with clipped action feedback, and no policy joint-target clipping.
Existing 23-DOF hardware target limits remain active.
The 20 ms period, joint mapping, default pose, action scale, observation scales
and command ranges match the training run.

The DreamWaQ deployment configuration is serialized as JSON.
Parkour maintains its own `hardware` section in `apps/parkour/config/t1_parkour.json`; hardware settings are no longer shared between programs.

Model paths are configured in each program's JSON, relative to the configuration directory.


## Depth World Model

`apps/world_model/models/actor.onnx` is exported from the local InstinctLab run
`t1_parkour_depth_world_model/20261123_175135_wm`,
using its highest-numbered checkpoint `model_12000.pt` (iteration 12000).
The exact checkpoint path, checkpoint/model SHA256 values and saved configuration hashes are recorded
in `apps/world_model/config/export_metadata.json`.

Architecture/export implementation is `instinct_rl.modules.depth_world_model`
in the local `/home/wsy/rl/InstinctLab` checkout (HEAD
`c31dfeb7d0165ad4f2bb5a94991a4982a6c41b47`).
The source project license is retained as `apps/world_model/LICENSE.InstinctLab`.
The ONNX contains only deployable depth, proprioception and recurrent-belief
inference. Teacher, critic, reconstruction and imagined-rollout training heads
are omitted. Runtime uses ONNX Runtime only; the source training tree is required
only to re-export via `apps/world_model/export_policy.py`.

Observation history, PD gains, default joint positions and action scales are
extracted from this checkpoint's saved training configuration. Deployment retains
the existing joint/hardware target limits. The recurrent state is reset together
with observation/action history. Validation and remaining deployment limitations
are described in `docs/WORLD_MODEL.md`.

## Explicit Depth Recovery

`apps/depth_recovery/models/actor.onnx` and `recovery.onnx` are exported from
`t1_parkour_depth_recovery/20261124_212041/model_15000.pt` in the same local
InstinctLab tree. The actor retains the trained depth recovery decoder and
recovered-depth encoder because both are part of action inference.
The standalone recovery model shares the checkpoint's decoder and blending
semantics. Checkpoint and artifact SHA256 values are recorded in
`apps/depth_recovery/config/export_metadata.json`; the source license is retained
in `apps/depth_recovery/LICENSE.InstinctLab`. See `docs/DEPTH_RECOVERY.md` for validation.
The MuJoCo virtual chest box in `apps/simulation/virtual_chest_box.py` adapts the
torso geometry and ray-box intersection semantics of InstinctLab's
`instinct_rl/utils/depth_occlusion.py::VirtualChestBox` to NumPy and MuJoCo.
