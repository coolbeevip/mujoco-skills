# Visual review against a reference

Use this workflow for high-fidelity scenes or a supplied visual target. A quick inspection needs only a representative render. For a high-fidelity reference request, plan at least four review passes with actual renderer output. Keep the same reference, named viewpoint and pose across comparisons. Make targeted changes between passes and repeat failed checks. Respect an explicit shorter scope.

## Establish the target

Inspect the supplied image before modeling. Identify camera height, horizon, vanishing directions, foreground subject, supporting equipment, negative space, key light direction and contact shadows. Pick physical scale anchors from the requested robot, task and known dimensions. Record estimates separately. Match perspective by adjusting the camera before changing object dimensions. Preserve official robot geometry, travel, reach, clearance and task boundaries.

Choose a named hero camera, an overview and a task close-up. Record the image size and crop. Use a [shared configuration](scene-architecture.md) for separate builders. Establish the physical baseline with [task-specific probes](physical-validation.md) before adding fine detail. Preserve a reproducible reset and a representative moving frame.

## Render, inspect, correct

| Pass | Inspect in the actual image | Typical corrections |
| --- | --- | --- |
| 1. Scale and composition | Compare subject height, horizon, floor area, station spacing and perspective against the same reference crop. Check a second view for hidden intersections. | Adjust focal length, camera position, major volumes and working clearances. Use real openings and supports. |
| 2. Equipment and function | Follow a part or tool through the station. Look for floating loads, inaccessible controls, missing drive ends, blocked doors, identical boxes standing in for machines and unsupported cables. | Add functional subassemblies such as motors, rollers, rails, handles, panel recesses, fittings, guards and mounting plates. Model only relevant surroundings. |
| 3. Materials and light | Inspect full-resolution crops. Check texture scale, edge highlights, surface variation, legibility, true darks and shadows beneath feet and workpieces. | Separate coating, bare metal, rubber and glass. Tune physically sized maps, bevels, roughness and light size. Correct clipped whites, flat shadows and repeated texture patterns. |
| 4. Final pose and motion | Compare the final hero, overview and contact views with the target. Inspect a moving mechanism, its shadows and occlusion. Check alignment with the native image. | Remove z-fighting and visual proxies, fix signage and material states, refine framing. Rerender affected views and rerun camera and physical checks. |

Build context in depth. In a factory, start with floor joints, aisle markings, walls, windows and practical overhead lights. Add safety mesh, service space, storage, trays and small labels where they clarify function. Keep paths usable. For close views, prefer real profiles, fasteners at joints, edge radii and readable decals over painted silhouettes. Exclude decoration from mass and contact, preserving functional guards and supports.

## Keep evidence

Use [Blender](blender-rendering.md) or the [requested renderer](visuals.md) and inspect the produced pixels. Use the same resolution, framing and visible groups for image comparisons. Record each pass with the file, camera, key or timestamp, visible discrepancy, change and result of the next render. Keep iteration scratch files outside the repository unless requested.

Compare the delivered interactive view separately when it matters. Offline lights and shaders may differ from Studio. Verify final paths from a clean directory and report remaining mismatches, approximations and unrendered views. A render log, a generated concept image or a successful compile cannot substitute for viewing the result.
