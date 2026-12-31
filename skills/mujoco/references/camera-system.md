# Calibrated camera checks

Use named MJCF cameras for sensor data. Give each one a role, a stable parent body,
a field of view and a target that can be checked in its image. For a mobile manipulator,
include a fixed overview, a base view for navigation and a wrist view for grasping.
Verify the wrist at both approach and contact. Keep presentation cameras separate.

## Schedule live observations

Set each sensor rate from the policy or perception pipeline. Keep physics, control, camera and video clocks independent. At a 2 ms physics step, a 20 Hz camera needs one image per 25 steps. Use a persistent scheduler per environment with the skill's `scripts` directory on the import path. Start after reset, before the first action.

```python
from mujoco_sensor_scheduler import CameraScheduler

cameras = {
    "base": {"fps": 20, "rgb": True, "depth": True},
    "wrist": {"fps": 10},
}
with CameraScheduler(model, cameras, width=640, height=480) as sensors:
    for step in range(500):
        fresh = sensors.sample(data)
        if "base" in fresh:
            frame = fresh["base"]
            consume(frame["time_s"], frame["rgb"], frame["depth_m"])
        # Apply controls at their own rate using sensors.latest as needed.
        mujoco.mj_step(model, data)
```

Call `sample` at every physics tick. Only due cameras render. The first call anchors all clocks and returns all views. Sampling uses current simulation time, skips missed deadlines and never steps physics. Nonintegral periods round up to the next tick without cumulative drift. `latest` holds timestamped frames by camera name. Treat cached arrays as read-only. Log observation age and model latency explicitly. Call `sensors.reset()` on each new episode, even when the reset time is unchanged. Recreate the scheduler when replacing the model.

Pass an empty mapping for state-only runs to avoid creating a renderer. RGB defaults on. Enable `depth` and `segmentation` only when needed. Segmentation returns privileged `geom` and `body` arrays. Use the same visible groups as calibration (default 0–2). Verify actual timestamps and counts, then compare identical action sequences with and without rendering. Use [offline replay](simulation-replay.md) for presentation video.

## Capture one synchronized state

Run from the skill directory with MuJoCo 4, NumPy and a working offscreen OpenGL
context. Replace the scene, key and camera names with those in the model.

```bash
python scripts/mujoco_camera_check.py scene.xml --key ready --cameras base wrist \
  --width 960 --height 540 --groups 0 1 2 --out-dir captures/ready

python scripts/mujoco_record.py scene.xml --key ready --steps 300 --stride 10 --out captures/run.jsonl
python scripts/mujoco_camera_check.py scene.xml --replay captures/run.jsonl --frame 24 \
  --cameras base wrist --out-dir captures/frame-24
```

Use a fresh directory per state. Omit `--cameras` to check all named cameras. Select
one keyframe or a zero-based recorded frame (default 0), or omit both for the
initial state. All views share one simulation time. Rendering uses MuJoCo's native
camera, depth and segmentation passes. No physics steps occur between passes.

Choose the same visible geom groups for every comparison. Groups 0, 1 and 2 are
visible by default. Exclude collision proxies and any roof that blocks an overhead
camera. The ray test uses the same group mask. Sites, rangefinder lines and tendons
are hidden.

## Read the capture

- `<file_stem>.png` contains RGB pixels. Find the filename stem by camera name in
  `calibration.json`. The stem escapes path separators.
- `calibration.json` records simulation time, resolution `[width, height]`, projection,
  intrinsics `K`, clipping distances, group mask, camera position in meters and
  camera-to-world rotations. Update the pose for every frame of a moving camera.
- `truth/<file_stem>.npz` contains `depth_m` along the optical axis and integer `geom`
  and `body` masks, all indexed by row and column. A label of -1 means background
  or a non-geom pixel. Look up nonnegative IDs in `truth/instances.json`.
- `truth/checks.json` contains per-view pass flags, ray counts and depth errors in
  meters. A failed camera returns a nonzero exit status.

Keep ground-truth labels and simulator world poses out of policy inputs. Expose
depth only when the deployment sensor and task contract allow it.

For pixel `[row, col]`, compute `[u, v, 1] = inv(K) @ [col + 0.5, row + 0.5, 1]`.
With axial depth `z`, the camera point is `[u*z, v*z, z]` in perspective and
`[u, v, z]` in orthographic projection. Transform it into world coordinates with
`position_m + rotation_RDF_to_world @ point`. The axes are right, down, forward.
`rotation_blender` uses right, up, backward. The effective frustum accounts for
off-center physical lenses. `fovy` is in degrees for perspective and meters for
orthographic cameras.

## Interpret the checks

The checker requires nonuniform RGB, finite depths within the clipping range and
consistent segmentation. It samples up to 400 pixel centers inside uniform 3×3
geom neighborhoods. At least 15 rays and 90% of samples must hit the labeled geom.
At least 95% of matching hits must agree in depth within 1 mm plus 0.2% of axial
depth. These are smoke-test tolerances. Inspect mismatches around transparent
surfaces, fine geometry and clipping planes. Passing does not establish task
visibility. Inspect the saved images for occlusion and confirm expected objects
in the masks before collecting demonstrations.
