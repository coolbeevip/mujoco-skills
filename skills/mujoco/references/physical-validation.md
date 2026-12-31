# Physical acceptance

Use this workflow when a scene must demonstrate physical behavior. Keep the [scene checks](scene-builder.md) and [training contract](training-readiness.md) for new scenes. Run headless at the requested initial pose before rendering. Record the scene revision, assets, timestep, baseline controls, test duration and measured tolerances.

## Run a baseline

From the skill directory, substitute the actual scene path and key. Omit `--key` for the model defaults. Choose a step count from the compiled timestep. At 2 ms, 30,000 steps cover 60 simulated seconds.

```bash
python scripts/mujoco_scene_check.py /path/to/scene.xml --key ready
python scripts/mujoco_acceptance.py /path/to/scene.xml --key ready --steps 30000 --out /tmp/baseline.json
```

The second command runs twice with fresh model copies and data, using the keyframe controls or reset defaults. It checks finite state, MuJoCo warnings and reproducible endpoints. Penetration is measured in meters. A passive pass establishes numerical behavior only. An unsupported part can fall reproducibly. Add assertions for the intended task.

## Idle stability

Run at the task initializer with the declared reset controls held constant. Start with one second for settling and five seconds for monitoring. Extend to 30–60 seconds for slow drift or delayed falls. Run scene-specific feedback controllers separately when needed.

```bash
python scripts/mujoco_scene_check.py scene.xml --key ready --audit-collisions \
  --settle-seconds 1 --idle-seconds 5 --report idle.json
```

The report includes the scene, key, timestep, issues, mesh inventory and per-joint measurements. Mesh candidates include nonzero masks and explicit contact pairs. Review their roles and justify precision meshes. Check noncontact geoms flagged for possible inertia contributions against the intended mass distribution. This inventory cannot establish which pairs actually collide or whether a proxy preserves a doorway. Probe task geometry separately.

Idle mode replaces the short `--steps` endpoint drift and humanoid standing heuristics. Initial penetration and layout checks still run. The legacy drop, XY and tilt thresholds apply only to the short mode. Idle mode checks every joint in its own coordinates. Free joints contribute both translation and rotation. Hinge and slide motion is measured in joint coordinates. Quaternion differences use the shortest rotation. The report gives maximum displacement from reset (including settling), maximum drift from the settled pose and peak speed in m/s or degrees/s. A child can move with its parent even with zero local drift.

Default peak limits are 0.05 m and 25 degrees. Drift limits are 0.005 m and 2 degrees. Adjust to measured task tolerances with `--idle-config idle-config.json`. Example for a scene with a door, a free robot and a supported payload:

```json
{
  "limits": {"drift_m": 0.001},
  "joints": {
    "door_hinge": {"peak_deg": 3, "drift_deg": 0.5},
    "robot_base": {"expected_motion": "Uncontrolled floating base during passive test"}
  },
  "support": [["payload_bottom", "table_top"]],
  "max_penetration_m": 0.002
}
```

Support pairs require a nonpositive contact distance at each sampled evaluation after settling. Use persistent pairs only. Penetration covers settling too. Contacts are sampled from each step and the final forward pass. Use the acceptance workflow below for intermediate solver probes. Expected motion keeps measurements visible and exempts only that joint's motion limits. It never exempts numerical failures or support checks. Document any unsupported robot and test standing separately before claiming balance.

## Exercise named equipment

Write a project-local JSON plan and supply `--plan /path/to/acceptance.json` in place of `--steps`. Compare the stage durations to actual physical travel and allow settling time. The following plan fits a horizontal +X belt at 2 ms with a free box and a position-controlled door. Replace the names and bounds with those from the model. The limits here are examples.

```json
{
  "max_penetration_m": 0.002,
  "repeat_atol": 1e-9,
  "stages": [
    {
      "name": "advance",
      "steps": 500,
      "surfacevel": {"belt": [0.1, 0, 0]},
      "ctrl": {"drive": 0.4},
      "joint": {"slide": [0.399, 0.401]},
      "dx": {"stock": [0.095, 0.105]},
      "speed": {"stock": [0.095, 0.105]},
      "touch": [["part", "belt"]],
      "avoid": [["part", "panel"]]
    },
    {
      "name": "stop",
      "steps": 100,
      "surfacevel": {"belt": [0, 0, 0]},
      "dx": {"stock": [0, 0.005]},
      "speed": {"stock": [0, 0.001]},
      "contact": [["belt", "part"]],
      "inside": {"part": "volume"}
    }
  ]
}
```

Each stage requires a unique name and positive integer step count. Commands persist until changed. The checker applies commands once per stage and never rewrites workpiece poses.

| Field | Interpretation |
| --- | --- |
| `ctrl` | Actuator name to scalar control, in that actuator’s units and range |
| `surfacevel` | Geom name to three local linear components in m/s, optionally followed by three angular components in rad/s. Three components clear any prior angular velocity |
| `joint` | Hinge or slide name to inclusive endpoint bounds in radians or meters |
| `dx`, `dy`, `dz` | Body name to inclusive signed world-axis displacement bounds in meters from the start of this stage |
| `speed` | Body name to inclusive bounds on final body-origin linear speed in m/s |
| `hold` | Body name to limits on motion throughout the stage and optional minimum contact fractions. See the example below |
| `touch`, `avoid`, `contact` | Unordered geom pairs required at least once, forbidden throughout, or required at the end, respectively. Counts nonpositive-distance solver contacts, including stage boundaries |
| `inside` | Box geom name to box site name. All eight corners must fit in the oriented volume at the endpoint. Define the site as the usable interior, including any documented tolerance for contact compression |

Optional `max_penetration_m` bounds the deepest reported contact overlap per stage. Choose it from geometry scale and contact softness. `repeat_atol` defaults to 1e-9 for the maximum absolute difference in stage-end qpos, qvel, activation, controls and time. The command emits JSON and returns nonzero on failure. Use a new report filename for each run.

Contact probes sample solver evaluations and integrated stage endpoints. Fast objects can still pass between samples. Reduce the timestep and repeat when travel per step approaches the thinnest feature. For RK4, run the checker in its own process. It temporarily observes all four force evaluations through MuJoCo's process-wide control callback and fails if a controller already owns that callback or the evaluations are unavailable.

## Powered holds and timestep sensitivity

A workpiece can end at its starting position after hundreds of small bounces. Separate approach and impact from the settled interval. Keep the belt powered against the raised gate during measurement. Follow with release and an independent stopped-belt control. For an accumulating line, also check a quiet window after the next part arrives.

This example assumes a 2 ms step, a local +X belt and a part that reaches the stop within one second. Replace names, times and limits with the scene's own values. Run with `python scripts/mujoco_acceptance.py scene.xml --key ready --plan hold.json --out hold-report.json`.

```json
{
  "timestep_divisors": [2, 4],
  "max_penetration_m": 0.002,
  "stages": [
    {
      "name": "approach",
      "steps": 500,
      "surfacevel": {"belt": [0.1, 0, 0]},
      "dx": {"stock": [0.02, 0.09]},
      "touch": [["part", "stop"]]
    },
    {
      "name": "blocked",
      "steps": 500,
      "hold": {
        "stock": {
          "max_span_m": 0.0001,
          "max_rms_speed_m_s": 0.001,
          "contact_fraction": {"belt": 0.99, "stop": 0.99}
        }
      }
    }
  ]
}
```

The probe samples the start and every integrated step, once per timestamp. `max_span_m` bounds each world-axis peak-to-peak displacement of the body origin. `max_rms_speed_m_s` bounds the root mean square of its linear speed. Review `span_xyz_m` and `rms_xyz_m_s` for lateral drift and vertical bounce. A contact fraction counts samples where any geom directly on that body has an active, nonpositive-distance contact with the named external geom. Multiple contact points count once. Check rotation, forces or articulated child bodies separately when relevant.

Each optional divisor reruns the entire plan twice from reset with a smaller timestep and proportionally more steps. Compare `trials` and `refinements` over identical physical windows. All runs must satisfy the bounds. Repeatability at one step size and passing several tolerances alone cannot establish convergence. Examine whether the measured motion approaches a consistent value, including timing of impact and release. For feedback control, replay commands at the same physical rate in the scene runtime.

If motion changes markedly under refinement, investigate contact geometry, effective friction after priority and mixing, impedance, damping and solver settings. Change one factor at a time. Retest penetration, free transport at multiple speeds, coast, gate contact and discharge. Keep genuine impact transients. Avoid pose resets, hidden constraints, disabling the drive or tuning away all vibration. Use physical measurements to justify material coefficients or claims of real vibration.

## Choose evidence by task

- **Transport**. Check travel at two speeds, contact with a raised gate and bounded net drift while another part advances. Check coasting after stopping. Lower the gate and confirm the released part loses belt contact and receives no remote drive. A blocked part may rebound. Check speed and sustained contact separately before claiming rest.
- **Containers and mechanisms**. Check free fall, support, settling and containment. A center point alone cannot prove containment. For compound shapes test every relevant piece or use a scene-specific fit test. Check door endpoints in both directions and clearance through the actual opening.
- **Manipulation**. Run the [grasp-chain check](scene-builder.md#6-grasping-tasks-require-a-minimal-grasp-validation) for contact, lift and release. A contact pair alone establishes neither force closure nor successful lifting.
- **Mobile robots**. Test representative dock poses, swept clearance and camera visibility. Report geometric reach, collision-free approach and successful execution separately. Retain scene-specific scripts for IK, navigation, automatic feeding, controller callbacks and randomized resets.

Rerun probes after changing visual detail or quality. Compare named joints, actuator ranges, task colliders, inertia, camera calibration and measured motion. Raw geom indices may change. Report failed stages and untested behaviors alongside successful ones.
