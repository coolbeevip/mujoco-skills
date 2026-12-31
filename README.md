# MuJoCo Skill

Use `$mujoco` in Codex to build robot scenes, simulate motion in MuJoCo Studio, and verify physical contacts.

## Quick start

Install [Node.js with npm](https://nodejs.org/en/download) and [Python 3.12](https://www.python.org/downloads/). In your project directory, install the skill and select **Codex** when prompted.

```bash
npx skills@latest add coolbeevip/mujoco-skills
```

Create a Python environment for [MuJoCo](https://pypi.org/project/mujoco/4.0.0/) and [MuJoCo Studio](https://pypi.org/project/mujoco-studio/4.0.0/).

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install mujoco==4.0.0 mujoco-studio==4.0.0 numpy==2.4.4
```

Studio includes live Filament rendering. To create scenes from scratch, install [Blender 5.2.1](https://www.blender.org/download/) for modeling and [curl](https://curl.se/download.html) for asset downloads.

Restart Codex in your project and try a prompt below.

## Gallery

### [Franka Panda Lab](https://github.com/coolbeevip/mujoco-panda-lab)

[![Franka Panda at the workbench in Motion Lab 07](https://raw.githubusercontent.com/coolbeevip/mujoco-panda-lab/main/renders/overview.png)](https://github.com/coolbeevip/mujoco-panda-lab)

> Use `$mujoco` to create a modern robotics lab. Model it in Blender, get a Franka Panda from MuJoCo Menagerie and realistic materials from Poly Haven and ambientCG, render with Filament, and verify physical collisions.

### [Industrial Sorting Workcell](https://github.com/coolbeevip/mujoco-industrial-workcell)

[![UR5e, conveyor, sorting bins and control cabinet inside the safety fence](https://raw.githubusercontent.com/coolbeevip/mujoco-industrial-workcell/main/renders/overview.png)](https://github.com/coolbeevip/mujoco-industrial-workcell)

> Use `$mujoco` to build an industrial sorting workcell with a UR5e and a Robotiq 2F-85 gripper. Stop the conveyor at the pickup point, use an overhead camera to identify each part, and sort the parts by color into three bins. Record each run for evaluation and replay.

### [TidyBot Precision Parts Factory](https://github.com/coolbeevip/mujoco-tidybot-factory)

[![Stanford TidyBot at the input conveyor, with storage racks, a CNC machine and the assembly station across the aisle](https://raw.githubusercontent.com/coolbeevip/mujoco-tidybot-factory/main/outputs/blender/factory_eye_level.png)](https://github.com/coolbeevip/mujoco-tidybot-factory)

> Use `$mujoco` to build a precision parts factory with the official Stanford TidyBot MJCF from MuJoCo Menagerie. Model two conveyors and a CNC machine in Blender, verify that parts stop at the gates in MuJoCo, and replay the same scene from the base and wrist cameras.

To [check for vibration at a stop](skills/mujoco/references/physical-validation.md#powered-holds-and-timestep-sensitivity), keep the belt running and measure workpiece motion and contact at every physics step. Repeat at finer timesteps and verify that the part moves again when the gate opens.

### [MicroDuck Garden House](https://github.com/coolbeevip/mujoco-microduck-garden-house)

[![MicroDuck faces a yellow ball beside the sunlit glass courtyard and Japanese maple](https://raw.githubusercontent.com/coolbeevip/mujoco-microduck-garden-house/main/renders/gallery.png)](https://github.com/coolbeevip/mujoco-microduck-garden-house)

> Use `$mujoco` to build a 13 × 12 m home around a glass courtyard with the Pollen Robotics MicroDuck. Inspect the same maple from four corners at robot height, check six moving doors and a 1.25 m circulation loop, and compare MuJoCo camera observations with Blender renders.
