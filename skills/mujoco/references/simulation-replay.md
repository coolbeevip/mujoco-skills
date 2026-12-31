# Record and replay simulation state

Use a separate recording for each reset. Run from this skill directory with Python 3.12, MuJoCo 4 and NumPy. Select a trusted local scene with portable dependencies. Save the actual episode seed, sampled parameters, resolved preset, controller version and task intent with frame zero.

## Record

```bash
python scripts/mujoco_record.py scene.xml --key ready --steps 500 --stride 10 --out runs/settle.jsonl
python scripts/mujoco_record.py scene.xml --key ready --plan acceptance.json --stride 10 \
  --seed 42 --metadata reset.json --out runs/trial.jsonl
python scripts/mujoco_replay.py scene.xml runs/trial.jsonl --episode
```

For the second example supply a JSON object such as `{"episode_id": 7, "preset": "day", "randomization": {"lighting": "day"}, "controller_version": "1.0"}`. Use the actual build or reset values. Both flags are optional provenance. They never reseed an RNG or apply model edits. Omit the seed for deterministic unseeded runs. The recorder stores a null seed in that case. The checksum covers the first frame's `episode` field and initial integration state together. The v1 header is unchanged. The `--episode` command and Python `read_episode(model, path, scene=scene_path)` return null or None for old recordings without metadata.

The first command steps under reset controls. The second applies the `ctrl` and `surfacevel` commands from a [physical validation plan](physical-validation.md). Run the acceptance checker separately to evaluate assertions. The CLI captures step zero, each stride and the final step. At a stage boundary the new command is active at that timestamp. Choose a stride dividing every stage length to retain each transition and a uniform frame rate.

When an existing controller advances the model, put the recorder around its actual synchronous loop. Run with this skill's `scripts` directory on the Python import path. Use the application's `episode_seed` and `sampled_parameters` from reset.

```python
from mujoco_record import Recorder

with Recorder(scene_path, model, "runs/episode.jsonl", seed=episode_seed,
              keyframe="ready", metadata={"randomization": sampled_parameters}) as run:
    run.capture(data)
    for _ in range(100):
        step_controller(10)  # Advance the application by ten physics steps.
        run.capture(data)
```

Call `capture` on the simulation thread or at a synchronized pause. Save the post-reset state before the first physics step, including any command already active at that timestamp. Supply JSON-compatible metadata. Save the full action sequence separately when stride skips controls. The recorder reads integration state without stepping. Times must strictly increase. It rejects warnings, nonfinite states and existing outputs. It publishes a completed file when the context exits successfully.

## Restore or encode

```bash
python scripts/mujoco_replay.py scene.xml runs/trial.jsonl
python scripts/mujoco_replay.py scene.xml runs/trial.jsonl --frame 12
python scripts/mujoco_replay.py scene.xml runs/trial.jsonl --video runs/trial.mp4 --camera overview
python scripts/mujoco_render_views.py scene.xml --replay runs/trial.jsonl --frame 12 --views hero --out-dir runs/hero
```

Replay checks the stream checksum, dependency digest, version and dimensions. It restores the sampled MuJoCo integration state, including controls, velocities, actuator state and warm start, then calls `mj_forward` without advancing time. Frame numbers are zero-based capture indices. In Python use `restore_frame(model, data, path, 12, scene=scene_path)` from `mujoco_replay` with a dedicated model and data. For every frame, iterate over `frames(model, data, path, scene=scene_path)` and consume the updated arrays before the next iteration.

The MP4 path requires FFmpeg with libx264, an offscreen OpenGL context, a named camera, positive even dimensions and at least two uniformly spaced captures. It uses actual simulation time and geom groups 0–2. Irregular samples remain valid for state inspection and individual [sensor captures](camera-system.md) or [Blender renders](blender-rendering.md).

## Verify the boundary

- Repeat the same seeded reset and actions in a fresh instance. Separately restore frame zero, reconstruct external state and repeat the same actions. Compare both trajectories with the recorded states at matching times under explicit tolerances.
- Compare initial, moving, stopping and final samples against the live run. Check time, joint and actuator state, equipment, world transforms and camera poses. Inspect transitions and failures in the video.
- The JSONL format records changes from the compiled XML for surface velocities and their enable flag, geom rotations and frame shortcuts, material IDs and geom RGBA. Use a model compiled from the same file. Keep other model fields fixed.
- External controller memory, random generators, user callbacks, moving UV phases and arbitrary runtime model edits need application-specific handling. A restored pose alone does not establish that a closed-loop run can resume. Test action replay and continuation separately when required. Use an application's own loader for other recording formats.
- Use trusted recordings. The checksum detects accidental changes. Keep the XML, dependencies and run metadata together.
