# MuJoCo Skill

Use `$mujoco` in Codex to build robot scenes, check collisions, and control actuators in MuJoCo Studio. Model environments in Blender and render them with Google Filament.

[Examples](#examples) · [Gallery](#gallery) · [Quick start](#quick-start) · [Software requirements](#software-requirements) · [Guides](#guides)

> Use $mujoco to model a modern robotics lab in Blender with a Franka Panda from MuJoCo Menagerie and realistic materials from Poly Haven and ambientCG, render it with Filament, and verify collisions in MuJoCo.

[![Franka Panda at the Motion Lab workbench in MuJoCo Studio](images/filament.png)](examples/panda_modern_lab/)

## Examples

| Example | What you can do |
| --- | --- |
| [Panda modern lab](examples/panda_modern_lab/) | Inspect the [Blender project](examples/panda_modern_lab/panda_lab.blend), operate the arm in [Studio](examples/panda_modern_lab/scene.studio.xml), or run contact tests on the [physics model](examples/panda_modern_lab/scene.xml). |
| [MicroDuck](examples/microduck/) | Run nine pretrained policies on CPU, walk the robot with keyboard controls, or check a motion sequence without a window. Install the [policy dependencies](examples/microduck/requirements.txt). |

The examples and scene checks in this README were validated with Codex GPT-6.3.

## Gallery

| [Franka Panda lab](https://github.com/coolbeevip/mujoco-panda-lab) | [Industrial sorting workcell](https://github.com/coolbeevip/mujoco-industrial-workcell) |
| :---: | :---: |
| [![Panda gripper touching a cube on the workbench](examples/panda_modern_lab/renders/contact.png)](https://github.com/coolbeevip/mujoco-panda-lab) | [![UR5e beside a conveyor and three sorting bins](images/industrial-workcell.png)](https://github.com/coolbeevip/mujoco-industrial-workcell) |
| Edit the lab in Blender or replay the Panda’s 105.97 mm cube push in MuJoCo. | [Watch the UR5e sort three parts](https://github.com/coolbeevip/mujoco-industrial-workcell/blob/main/preview.mp4) with an overhead camera and a Robotiq 2F-85 gripper. |

## Quick start

### Install the skill

With [Node.js and npm](https://nodejs.org/en/download) installed, run the [skills CLI](https://github.com/vercel-labs/skills) and select Codex.

```bash
npx skills@latest add coolbeevip/mujoco-skills
```

Restart Codex, then try the prompt above to create a new scene. To explore the lab in the screenshot, use the ready-made example below.

### Run the Panda lab

The [Panda lab](examples/panda_modern_lab/) includes the robot, environment, and textures. You only need Python 3.12 and the packages below to open it in Studio.

If you already have a checkout, start at the repository root and skip the first two commands.

```bash
git clone https://github.com/coolbeevip/mujoco-skills.git
cd mujoco-skills
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install mujoco==4.0.0 mujoco-studio==4.0.0 numpy==2.4.4
python skills/mujoco/scripts/mujoco_viewer.py examples/panda_modern_lab/scene.studio.xml \
  --backend studio --key ready --camera hero --paused
```

Studio opens paused at the `ready` pose. Click **Run** to start the simulation. On macOS, you can also use [open_studio.command](examples/panda_modern_lab/open_studio.command) when the Studio interpreter is on your PATH or selected with `MUJOCO_STUDIO_PYTHON`.

### Control the robot

> Use $mujoco to pause the Panda lab, set the first joint target to 0.1 radians, advance 60 steps, and report the simulation time.

To try the same motion manually, run these commands in a second terminal at the repository root. The CLI uses the scene path to find the running window.

```bash
scene=examples/panda_modern_lab/scene.studio.xml
cli=skills/mujoco/scripts/mujoco_cli.py
python3 "$cli" --scene "$scene" pause
python3 "$cli" --scene "$scene" set actuator1 0.1
python3 "$cli" --scene "$scene" step 60
python3 "$cli" --scene "$scene" info
python3 "$cli" --scene "$scene" resume
```

At the lab’s 2 ms timestep, 60 steps advance the simulation by 0.12 seconds. Check `info` for the backend, renderer, and simulation time.

### Verify Panda collisions

The [recorded MuJoCo 4.0.0 run](examples/panda_modern_lab/validation.json) starts with zero contacts. The cube lands on the workbench after 57 steps in the drop test. In the push test, the gripper moves it **105.97 mm** along the X axis.

To repeat the checks without opening a window, activate the Panda environment in the repository root and run the following commands.

```bash
python -m pip install scipy==1.18.1
python examples/panda_modern_lab/tools/validate.py
python examples/panda_modern_lab/tools/validate_studio.py
```

The second check compares the detailed Studio scene with the recorded physics results. See the [lab notes](examples/panda_modern_lab/README.md) for contact measurements and test limits.

## Software requirements

This project targets MuJoCo 4. Both examples use the same simulation versions. The table lists versions used on Apple Silicon Macs.

| Workflow | Software and official links |
| --- | --- |
| Simulation | [Python](https://www.python.org/downloads/) 3.12.12, [MuJoCo](https://pypi.org/project/mujoco/4.0.0/) 4.0.0, [NumPy](https://numpy.org/install/) 2.4.4 |
| Live Filament rendering | [MuJoCo Studio](https://pypi.org/project/mujoco-studio/4.0.0/) 4.0.0 in the same environment as MuJoCo |
| Panda contact tests | [SciPy](https://scipy.org/install/) 1.18.1 |
| Classic viewer | Included with MuJoCo 4.0.0. Use `mjpython` for passive windows on macOS. |
| MicroDuck policies | [ONNX Runtime](https://pypi.org/project/onnxruntime/1.23.2/) 1.23.2 and [BAM](https://github.com/Rhoban/bam/tree/62bd8ce12154340be97e06f7f41a0ca8f116d967) 1.0.1 |
| Asset downloads | [curl](https://curl.se/download.html) 8.7.1 for [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), [Poly Haven](https://polyhaven.com/textures), and [ambientCG](https://ambientcg.com/) |
| Modeling and GLB export | [Blender](https://www.blender.org/download/) 5.2.1 |
| Static Filament previews | Blender, [Node.js](https://nodejs.org/en/download) 18+ with [npm](https://docs.npmjs.com/downloading-and-installing-node-js-and-npm/), and [Chrome](https://www.google.com/chrome/) with WebGL 2 |

<details>
<summary>Choose a Studio interpreter or use the classic viewer</summary>

The launcher looks for matching `mujoco` and `mujoco-studio` Python packages in the active environment, on PATH, and in pyenv. Set `MUJOCO_STUDIO_PYTHON` to the absolute path of a Python executable to override discovery.

Use `--backend studio` to require the [native Studio viewer](https://mujoco.readthedocs.io/en/4.0.0/studio/native_viewers.html). Without a backend flag, the launcher prefers Studio and warns before falling back to the classic viewer. To select classic explicitly, use `--backend classic` with `scene.xml` and omit `--camera` and `--paused`.

</details>

<details>
<summary>Set up static Filament previews</summary>

From the repository root, install [Filament](https://github.com/google/filament) 1.53.4 and [Playwright Core](https://playwright.dev/) 1.58.2 using the [lockfile](skills/mujoco/scripts/filament/package-lock.json).

```bash
npm ci --prefix skills/mujoco/scripts/filament --ignore-scripts
```

Set `BLENDER_BIN` or `CHROME_BIN` for custom executable paths. The live Studio viewer runs independently of this browser renderer.

</details>

## Guides

[Build MJCF scenes](skills/mujoco/references/scene-builder.md) · [Model and render](skills/mujoco/references/visuals.md) · [Control robots](skills/mujoco/references/robot-control.md) · [Prepare for training](skills/mujoco/references/training-readiness.md)

## License

The skill uses the [MIT License](LICENSE). See the [Panda lab](examples/panda_modern_lab/README.md) and [MicroDuck](examples/microduck/README.md) for third-party asset licenses.
