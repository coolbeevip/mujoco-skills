# Blender modeling and Filament previews

Use the skill directory as the working directory for these examples. Resolve scene paths separately. Run only the stages the user needs. Use Python 3.12, MuJoCo 4 and NumPy for scene processing. The static workflow also uses Blender 5.2, Node 18 or later and Chrome.

- Existing MJCF → PNG. Use the default MuJoCo renderer for routine inspection or `--backend filament` for PBR presentation.
- Existing MJCF → editable geometry. Use `--backend blender` to save a packed Blender project and GLB at the selected pose. This only needs Python, MuJoCo, NumPy and Blender.
- Recorded motion or calibrated presentation → [Blender rendering](blender-rendering.md). Render the same state and named cameras with Cycles or EEVEE. For reference matching, follow the [visual review workflow](visual-quality.md).
- New environment → MJCF. Author the static surroundings in Blender and export a separate include. Keep the robot, movable objects, contact parameters, sensors, actuators and keyframes in MuJoCo. Follow [scene-builder.md](scene-builder.md) and [training-readiness.md](training-readiness.md) when creating scenes.

## Live Filament in Studio

Start `python3 scripts/mujoco_viewer.py /path/to/scene.xml --backend studio` and use [the controller](robot-control.md). Studio renders the simulation snapshots directly in its desktop window. This path needs matching MuJoCo and Studio Python packages, tested with 4.0.0 on macOS arm64. It needs no browser, Node or Blender at runtime.

Studio reads the loaded MJCF. To reproduce Blender details, export static decoration with UVs, set density, contype and conaffinity to zero, and reference the color, roughness and normal textures in MJCF material layers. Reuse collision proxies and articulated bodies. A GLB snapshot or an offline material override alone has no effect on Studio. For an enriched XML variant, document both paths and compare initial state, controls and contact tests with the original. Verify the actual window as well as frame timestamps.

## Assets

Use a local verified copy when available. Otherwise fetch individual asset IDs into new directories. These commands need curl and HTTPS access.

```bash
python scripts/mujoco_assets.py menagerie universal_robots_ur5e --revision 0b8773ab17a2472e819ac366cd9f73d4df352435 --out-dir /tmp/cell/ur5e
python scripts/mujoco_assets.py polyhaven wood_table_001 --out-dir /tmp/cell/wood
python scripts/mujoco_assets.py ambientcg Concrete034 --out-dir /tmp/cell/concrete
```

- Choose the correct [Menagerie](https://github.com/google-deepmind/mujoco_menagerie) directory and variant. With no revision, the tool resolves main to a commit. It reads the public Git tree, downloads that directory from jsDelivr or GitHub and verifies Git blob IDs. Inspect the model README, license and external dependencies. Preserve notices, even for mesh derivatives. A robot may need additional directories or a newer MuJoCo version. Load its supplied scene before composition.
- [Poly Haven](https://polyhaven.com/our-api) and [ambientCG](https://docs.ambientcg.com/license/) texture assets are CC0. Identify the source in the handoff. Start with 1K, increase to `--resolution 2K` or `4K` for closeups if available. The downloader expects diffuse/color, OpenGL normal and roughness maps, plus standalone metalness where available. For other layouts supply local maps. Keep `source.json` with paths, hashes and source information. Reuse saved files for reproducibility.
- Do not infer friction, stiffness or contact geometry from visual textures.

### Verify offline assets

Check the files listed in each downloader `source.json` before assembly. Record the scene's complete MJCF dependency list after assembly and check it again from a clean copy.

```bash
python scripts/mujoco_asset_verify.py /tmp/cell
python scripts/mujoco_asset_verify.py /tmp/cell/scene.xml --write /tmp/cell/dependencies.json
python scripts/mujoco_asset_verify.py /tmp/cell/scene.xml --check /tmp/cell/dependencies.json
```

Directory checks verify SHA-256 and any recorded Git blob IDs. XML checks use MuJoCo 4 to discover includes and referenced assets. Use trusted local XML with relative references. MuJoCo reads includes before the script can check their paths.

The default boundary is the nearest project marker (`.git`, `pyproject.toml` or a `scenes/` layout), falling back to the XML directory. Pass `--root /tmp/cell` for other layouts with shared assets. The digest is independent of checkout location. Keep the trusted manifest with the project. Verify external PBR maps and Blender sources separately if MJCF does not reference them. Compile and test the model after verification.

## Author static surroundings in Blender

Work in metres with Z up and Unit Scale 1. Save a separate source .blend. Use an isolated background session when generating a scene with bpy. Apply reflections and shear, give each mesh thickness and at most one material, and unwrap UVs for textured surfaces. Keep texture scale consistent with object dimensions. Give each object a stable unique name. Assign the string custom property `mj_role` on each mesh to export, for example `obj["mj_role"] = "solid"`.

| Role | Export |
| --- | --- |
| `solid` | Evaluated OBJ visual and a separate oriented bounding box for collision |
| `visual` | Visual only, with zero density and disabled contacts |
| `box` | Box collision only, hidden in group 3 |
| `sphere` | Group 3 collision sphere with three equal diameters |
| `cylinder` | Group 3 collision cylinder along local Z with equal X/Y diameters |
| `capsule` | Group 3 collision capsule along local Z with equal X/Y diameters and taller Z extent |
| unset | Ignored, useful for guides or robot reference geometry |

For collision-only roles, fit a separate guide mesh to the intended outer dimensions in local axes. Rotate the object to aim its axis. The exporter uses evaluated bounds including scale. Capsule height includes both end caps. Pair these guides with a `visual` mesh. A `solid` already supplies a box.

Use separate proxies for openings, shelves and concave shapes. A single bounds box would block free space. Export samples the current frame and active view layer. It preserves mesh UVs and viewport color. Bake complex materials to maps before reuse. Lights, animation, rigs, instances and arbitrary shader graphs do not transfer to MJCF.

```bash
blender --background --factory-startup --disable-autoexec --python-exit-code 1 /tmp/cell/stage.blend --python scripts/blender_to_mjcf.py -- --out-dir /tmp/cell/environment
python scripts/mujoco_scene_check.py /tmp/cell/environment/environment.xml
```

Use a new output directory. Include `environment/environment.xml` at the top level of the scene. Check the global compiler settings, especially `meshdir` and `assetdir`. When combining packages, scope file paths to each package in a derived XML and remove conflicting directory defaults there. Check for name collisions and inherited geom defaults. Run the physical checks again on the assembled model. Verify support, clearance and initial robot poses against the source. Keep the original .blend for edits and regenerate the environment after changes.

## Export and render

Set `BLENDER_BIN` to the executable if Blender is outside PATH and the standard macOS location. The static Filament exporter also needs Node 18+, npm, and Chrome with WebGL 2. Set `CHROME_BIN` for another Chromium executable. Install the locked local renderer dependencies once, only for WebAssembly previews.

```bash
npm ci --prefix scripts/filament --ignore-scripts
```

For custom PBR textures save a JSON file such as `/tmp/cell/pbr.json`. Keys select visible geoms or MJCF materials by name. Directories resolve relative to the JSON. Geom overrides take precedence. Unused selectors fail to catch stale bindings.

```json
{
  "geom:worktop": "wood",
  "material:floor_finish": "concrete"
}
```

Provide `color.jpg` (sRGB), optionally `normal.jpg` (OpenGL), `roughness.jpg` and `metallic.jpg` (linear data). PNG also works. Material overrides affect the snapshot only. Mesh textures require UVs. Check UV orientation and scale in the render.

```bash
python scripts/mujoco_render_views.py /tmp/cell/ur5e/scene.xml --key home --backend blender --out-dir /tmp/cell/edit
python scripts/mujoco_render_views.py /tmp/cell/scene.xml --key home --backend filament --materials /tmp/cell/pbr.json --save-model --views hero top front --out-dir /tmp/cell/preview
```

Use an existing key name, omit `--key` for qpos0 or select a [recorded pose](simulation-replay.md) with `--replay runs/trial.jsonl --frame 12`. Omit `--materials` to use compiled colors and 2D RGB, roughness, metallic and normal layers. Use a fresh output directory to preserve edits. Check PNG dimensions, nonblank content, framing, shadows and pose. Report failures explicitly if the requested backend cannot run.

The exporter reads world-space geom transforms after forward computation, includes the default visible groups (0–2), omits transparent helpers and uses the compiled mesh vertices without reapplying scale. Blender converts Z up to glTF Y up. Filament uses MuJoCo free-camera poses with its own directional light and ambient fill. Playwright supplies the local WASM runtime and embedded GLB directly to headless Chrome. Rendering needs no server or asset upload.

Supported rigid geometry includes planes (finite preview extent), boxes, spheres, ellipsoids, capsules, cylinders and meshes. Height fields and SDFs are unsupported. Sites, tendons, flexes, skins, skyboxes, original lights, exact texture projection and full MJCF material semantics are outside this path. Blender may repair duplicate faces in the visual copy. The resulting .blend and GLB are editable static snapshots. For live motion use the managed MuJoCo viewer. Keep training observations and physics independent of these previews.
