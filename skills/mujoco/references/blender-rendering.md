# Synchronized Blender rendering

Use this for presentation PNGs or checking visual alignment. Use Studio 4 with live Filament for interaction, [native captures](camera-system.md) for sensor data and [static export](visuals.md#export-and-render) for a GLB. The synchronized path takes the compiled MJCF geometry and poses directly. It runs no second physics simulation.

## Render the same state

Run from this skill directory. Use Blender 5.2 in the background. Set `BLENDER_BIN` if the executable is outside PATH and the default macOS location. Substitute actual camera names and a [recording](simulation-replay.md) from the same scene.

```bash
python scripts/mujoco_blender_sync.py scene.xml --key ready --cameras overview wrist \
  --renderer eevee --samples 16 --out-dir renders/preview
python scripts/mujoco_blender_sync.py scene.xml --replay runs/trial.jsonl --stride 5 \
  --cameras overview wrist --check-only --out-dir renders/alignment
python scripts/mujoco_blender_sync.py scene.xml --replay runs/trial.jsonl --frame 12 \
  --cameras overview --width 1600 --height 900 --renderer cycles --samples 64 \
  --bevel-mm 1 --save-model --out-dir renders/detail
```

Use a fresh directory per run. With a recording, omit both `--frame` and `--stride` to render all captured frames. Stride counts captured frames. `--save-model` packs a single editable scene at the first selected pose. The other frames are rendered individually. Respect the user's renderer choice. Cycles attempts Metal on macOS and defaults to CPU when unavailable. Retry a failed Metal render with `--cpu` in a new directory. EEVEE requires a working graphics device.

## Compare and refine

- Check `sync.jsonl` for the frame, time, visible groups, camera calibration, renderer, device and output per view. `--check-only` creates no PNGs. The worker checks visible geom world transforms against the exported values (position under 0.1 mm, rotation matrix elements under 1e-5) and projects nine frustum points through Blender (maximum error 0.1 pixel). Compare actual images as well. Projection agreement alone cannot catch a missing texture or a blocked camera.
- Render the [native camera](camera-system.md) at the same frame, resolution and `--groups`. Check silhouettes, occlusion, fingertip alignment, support and camera motion. Keep MuJoCo geometry IDs as the correspondence key even for unnamed or duplicate-looking parts. Hide collision proxies. Confirm roof and ceiling visibility separately for overhead views.
- Compiled 2D RGB, roughness, metallic and normal layers use mesh UVs or an approximation of uniform tiling. For external PBR sets use the same `--materials` selector file as [static export](visuals.md). Verify tiling at known dimensions. Packed ORM maps and procedural shaders need separate conversion.
- The worker interprets display colors as sRGB, uses AgX and positions two area lights relative to the model center and extent. If a tightly framed robot leaves the room dark, set `--light-span` to the room scale in meters. Check the lights are inside the ceiling, then adjust `--exposure` in stops. Use the editable file or a project builder for authored lighting.
- Optional `--bevel-mm` rounds only the presentation edges of boxes and cylinders. Leave it at zero for correspondence checks. To avoid dark overlaps on painted markings, very thin, broad decorative boxes with disabled contacts cast no Cycles shadows. Keep the actual collision model unchanged.
- This path supports visible rigid meshes and primitives with a fixed visible set. It omits sites, tendons, deformable surfaces and sensor overlays. For changed visibility, export separate poses. For bespoke animation or procedural shaders, feed the same recorded transforms into the project builder and validate its outputs.
