---
name: mujoco
description: "Build, validate, control and render MuJoCo/MJCF robot scenes. Use for reference-based Blender modeling, Menagerie robots, Poly Haven or ambientCG materials, live Studio 4 and Filament, classic viewer operation, actuator and contact tests, calibrated RGB/depth/segmentation, deterministic recording, synchronized Blender renders and robot learning preparation."
---

# MuJoCo

Create physically meaningful scenes that can be reused for robot learning. Preserve the user's requested task and distinguish scene preparation from implementing or running a training system.

Choose the relevant guides. A simple inspection or viewer request needs only its own workflow.

- **MuJoCo Scene Builder**: Create or modify `MJCF` / `XML`, build scenes, place robots/tables/objects, fix `body` / `joint` / `geom` / `site` / `contact` / `inertial` structure, compile/debug models, and open scenes for visual inspection.
  Read [references/scene-builder.md](references/scene-builder.md).
- **Modeling and rendering**: For Blender authoring, asset downloads, photorealistic material requests, editable scenes, GLB or Filament previews, read [references/visuals.md](references/visuals.md). Use Blender for static surroundings, Menagerie for matching robots and Poly Haven or ambientCG for PBR maps. Keep articulated physics in MJCF. Use native Studio 4 with live Filament for interaction. Use the WebAssembly renderer for static PBR exports. Report asset provenance and any visual approximations.
- **MuJoCo Robot Control**: Inspect model structure, start a viewer, execute actuator control, run minimal control experiments, open/close grippers, and distinguish model problems from control-chain problems.
  Read [references/robot-control.md](references/robot-control.md).
- **Training Preparation**: For every newly created robot scene, read the scene foundation and contract sections of [references/training-readiness.md](references/training-readiness.md). For explicit training, reinforcement learning, dataset generation, or environment implementation requests, also read its runtime and validation sections. Opening, listing, or inspecting an existing scene does not require creating training artifacts.

## Specialized workflows

| When requested or required by the task | Guide and entry point |
| --- | --- |
| Match a reference image or build a high-fidelity environment | [Visual quality](references/visual-quality.md) — inspect actual renders and iterate at a fixed viewpoint |
| Share dimensions across builders, sample presets or change render quality | [Scene architecture](references/scene-architecture.md) — `scripts/mujoco_scene_config.py` |
| Verify local assets and package dependencies offline | [Asset verification](references/visuals.md#verify-offline-assets) — `scripts/mujoco_asset_verify.py` |
| Check idle stability, transport, contact, containment, clearance or mechanisms | [Physical validation](references/physical-validation.md) — `scripts/mujoco_scene_check.py`, `scripts/mujoco_acceptance.py` |
| Diagnose jitter, slipping or drift under a sustained load | [Powered holds and timestep sensitivity](references/physical-validation.md#powered-holds-and-timestep-sensitivity) — use `hold` and `timestep_divisors` in an acceptance plan |
| Schedule sensor observations or check named camera calibration | [Camera system](references/camera-system.md) — `scripts/mujoco_sensor_scheduler.py`, `scripts/mujoco_camera_check.py` |
| Capture a run, reproduce a failure or make a video | [Simulation replay](references/simulation-replay.md) — `scripts/mujoco_record.py`, `scripts/mujoco_replay.py` |
| Render a pose or trajectory through calibrated Blender cameras | [Blender rendering](references/blender-rendering.md) — `scripts/mujoco_blender_sync.py` |

For combined tasks:

1. Use the requested upstream robot model. Establish units, task boundaries, interfaces and a reproducible reset. Test support, motion and contacts before adding visual detail.
2. Keep MuJoCo authoritative for physics. Use Robot Control for interaction and a synchronous headless runtime for repeatable trials. Drive offline renderers from the same state and camera. Keep simulation truth separate from policy inputs.
3. Repeat task checks after visual changes. Report measured results, failed checks, visual approximations and the highest readiness level actually demonstrated.

## Shared Rules

- For new or materially changed scenes, separate detailed visuals from task-accurate collision proxies. Run the [idle check](references/physical-validation.md#idle-stability) with `--audit-collisions` at the intended reset. Record settling, drift, expected motion and unresolved contact risks. Keep simple previews lightweight.
- When a part should stay put under a continuing drive, test the [loaded hold](references/physical-validation.md#powered-holds-and-timestep-sensitivity) after impact with the drive still active. Check motion and contact throughout the hold, then verify release. Repeat at finer timesteps before attributing persistent vibration to hardware.
- For pixel observations, schedule each camera on simulation time at its consumer rate. For recorded episodes, capture the actual reset seed, sampled parameters and initial integration state before stepping. Keep state-only runs headless.
- Do not invent MuJoCo tags, attribute names, or default behaviors. If syntax is uncertain, use official docs and existing models in the current workspace as the source of truth.
- Clarify missing choices that change robot identity, task objective, control semantics, or physical boundaries. Use stated, reversible defaults for layout details and presentation; do not block scene preparation on a future RL algorithm or framework choice.
- New robot scenes should preserve real degrees of freedom, meaningful collisions, stable named interfaces, and reproducible initialization. Do not add hidden balance aids, object attachment, or scripted success to make a training scene appear functional. Respect an explicit preview-only request and label its limitations.
- The default output directory is `~/Documents/mujoco`. If the user does not provide an absolute path, prefer saving, searching, or resolving models there.
- When the user asks to "list all scenes", read only from `~/Documents/mujoco` by default, and return only first-level directory names as scene names. Do not recursively expand files.
- When the user only says "open MuJoCo" or "open a scene.xml", infer intent first:
  - If the goal is to check whether a scene opens normally, use Scene Builder.
  - If the follow-up involves robot operation, also load Robot Control.
- When reporting results, always state the final model path, the command or script entry point you actually used, and any risk that remains unverified.

## Official References

- MuJoCo modeling: `https://mujoco.readthedocs.io/en/stable/modeling.html`
- MuJoCo python: `https://mujoco.readthedocs.io/en/stable/python.html`
- MuJoCo api: `https://mujoco.readthedocs.io/en/stable/APIreference/index.html`

## Scripts And Resources

- Interactive simulation uses `scripts/mujoco_viewer.py` with Studio 4 and live Filament by default. Prefer the documented Studio XML when a scene provides one. Check `info` for the selected version, backend and renderer. Use `--backend studio` when required, or `--backend classic` for compatibility.
- Control and query entry point: `scripts/mujoco_cli.py`
- Scene physical sanity checker: `scripts/mujoco_scene_check.py`
- Grasp-chain verifier: `scripts/mujoco_grasp_check.py`
- Offscreen multi-view renderer: `scripts/mujoco_render_views.py`
- Blender and GLB export: `scripts/mujoco_render_views.py --backend blender`. Filament PNGs: `--backend filament`, optionally with `--materials` and `--save-model`.
- Blender static environment exporter: `scripts/blender_to_mjcf.py` (run inside Blender)
- Robot and texture downloads: `scripts/mujoco_assets.py`
- Environment and path helpers: `scripts/env_bootstrap.py`, `scripts/path_utils.py`
- Training contract, headless runtime requirements, and acceptance matrix: `references/training-readiness.md`
- Resolve bundled scripts relative to this skill directory, not the generated scene's working directory. The existing scene/grasp checkers provide partial diagnostics, not a complete training-readiness gate.
- Do not preload the entire `scripts/` directory. Open a script only when you need to execute or modify it.
