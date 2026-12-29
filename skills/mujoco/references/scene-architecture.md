# Shared scene configuration

For a scene with multiple layouts, randomization or separate MJCF and Blender builders, resolve one JSON recipe before building. A single hand-authored MJCF can stay self-contained.

## Define a scene

Keep shared dimensions, names, station transforms, camera poses and physical parameters in `scene`. Use metres, seconds, kilograms and radians, a right-handed Z-up world and explicit local frames. For example, save this as `recipe.json`.

```json
{
  "scene": {
    "timestep_s": 0.002,
    "table": {"size_m": [1.2, 0.8, 0.04], "top_z_m": 0.8},
    "part": {"x_m": 0.1, "side_m": 0.04, "mass_kg": 0.05}
  },
  "presets": {
    "trial": {"part": {"x_m": {"uniform": [-0.15, 0.15]}}},
    "heavy": {"part": {"mass_kg": 0.08}}
  }
}
```

The `default` preset uses the base scene unless explicitly overridden. Each named preset updates existing fields recursively and replaces lists as a whole. Use `{"uniform": [min, max]}` for finite, ordered numeric bounds. Sampling follows sorted object keys and array order with a local random generator. Record the resolved values with each run. The seed alone cannot reproduce a modified recipe.

## Build both representations

```bash
python scripts/mujoco_scene_config.py recipe.json --preset trial --seed 42 --quality balanced --out resolved.json
```

Omit `--out` to print JSON. With `--out`, choose a new file. Pass its path to both builders and read the same values in each.

```python
import json
from pathlib import Path

config = json.loads(Path("resolved.json").read_text(encoding="utf-8"))
scene, render = config["scene"], config["render"]
table, part = scene["table"], scene["part"]
center = (part["x_m"], 0, table["top_z_m"] + part["side_m"] / 2)
```

- In MJCF, convert full box dimensions to half-sizes. Use the shared transforms for collision bodies, free objects and cameras. Set mass and timestep from `scene`. Apply `render["mjcf"]` only to `<visual><quality .../></visual>` as `shadowsize` and `offsamples`.
- In Blender, use full dimensions, the same object names and frame origins, and `bpy.context.scene.cycles.samples = render["cycles_samples"]` for Cycles. Keep decorative meshes out of the collision model. For replay, drive moving objects from recorded physics poses.
- Compare world transforms and dimensions at reset, then check contact, reachability and camera coverage for each variant. The resolver checks numeric bounds. Builders must validate domain constraints such as positive mass, support and clearance.

Choose `low` for quick previews, `balanced` for iteration or `high` for final renders. For a fixed preset and seed, only `render` changes. Compare compiled physical parameters and a stepped trajectory across quality settings. XML hashes can differ because visual settings are serialized.
