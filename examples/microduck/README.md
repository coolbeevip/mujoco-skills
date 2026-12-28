# MicroDuck on MuJoCo 4

Run nine pretrained MicroDuck policies on CPU with MuJoCo 4.0.0, ONNX Runtime and the BAM motor model. The three entry points share one physics loop and require no CUDA or training.

| Entry point | Purpose | Expected result |
| --- | --- | --- |
| `python sequence.py` | Measure standing, walking, turning, deceleration and balance | `passed` |
| `mjpython keyboard.py` | Control the robot from a terminal on macOS | `stopped` on normal exit |
| `python policy_demo.py --policy all` | Run each policy and check recovery | `executed` for each policy |

## Quick start

Use Python 3.12, Git and network access for the initial install and downloads. The pinned BAM revision requires Python `>=3.12,<3.13`. Tests ran on Apple Silicon with macOS 15.7.3. Linux remains unverified.

Start at the repository root. **Use a fresh environment when migrating from MuJoCo 3.** An in-place upgrade can remove shared files such as `mujoco._specs` and `mjpython`. If `.venv` already contains the old installation, choose a new directory name in the next two environment commands. The asset cache is independent of the environment.

```sh
cd examples/microduck
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python assets.py prepare
python sequence.py
```

A successful run exits with code 0 and prints JSON with three runs and stage measurements. On failure, the program returns a nonzero exit code, reports the cause and marks remaining runs `not_executed`.

## Keyboard controls

Run `mjpython keyboard.py` in the activated environment on macOS. Keep input focus in the **launching terminal**. The passive viewer receives a copy of the model and state. Mouse input controls the camera without changing the simulation.

| Key | Command |
| --- | --- |
| `w` | Move forward at a requested 0.3 m/s |
| `a` / `d` | Turn left / right at a requested ±1.2 rad/s in walk mode |
| Space / `s` | Clear motion and balance in base mode |
| `q` | Quit |

**Releasing a key keeps the command active.** Each recognized motion key replaces the entire command. Uppercase and unknown keys are ignored. Key combinations are unsupported. The robot can sway while balancing.

The terminal prints `INPUT` with the state at each recognized key, `BEHAVIOR` on stage changes and `RESULT` on normal exit. Closing the window ends the session. Ctrl+C, invalid physics and failed safety checks exit with a nonzero code and restore terminal settings. If the GUI fails, check that you used `mjpython`. Use `python sequence.py` on a headless machine.

### Walking and ball scenes

```sh
mjpython keyboard.py --mode walk
mjpython keyboard.py --mode walk --ball
```

The default scene is `.cache/model/scene.xml`. With `--ball`, the runtime uses `scene_ball.xml`. Each kick places the ball in front of the selected foot at zero velocity and leaves the robot pose unchanged. Without the ball, the kick policy still runs.

| Policy | Key | Behavior |
| --- | --- | --- |
| `alpha_stand.onnx` | Space / `s` | Balance with zero motion command |
| `alpha_walking.onnx` | `w`, `a`, `d` | Walk or turn |
| `alpha_sitstand.onnx` | `y` | Sit and hold, then press again to rise |
| `alpha_ground_pick.onnx` | `g` | Reach down for 2.8 s |
| `ball_kick_left.onnx` | `k` | Left kick for 0.5 s |
| `ball_kick_right.onnx` | `l` | Right kick for 0.5 s |
| `roulade.onnx` | `r` | Single roll for 1 s |

Press space and wait for balance before starting an action. The controller requires zero commanded motion, no head or torso contact with the ground, torso tilt ≤20° and horizontal base speed ≤0.15 m/s. Check `INPUT.response` for rejection reasons.

The sit/stand policy receives a pose flag of 1 while seated. After at least 2 s, another `y` sets it to 0 for a 1 s rise. Ground pick uses a 4 s cosine/sine cycle ending at phase 0.7. Kicks and rolls take zero commands.

### Roller scene

Run `mjpython keyboard.py --mode roller` to load `scene_rollers.xml`. Restart to switch models.

| Policy | Key | Behavior |
| --- | --- | --- |
| `roller.onnx` | `w` | Request 0.3 m/s forward |
| `roller.onnx` | `a` / `d` | Request ±0.5 rad relative heading error with zero forward speed |
| `roller.onnx` | Space / `s` | Balance at zero command |
| `roller_crouch.onnx` | `c` | Crouch for 3.5 s, ending at phase 0.7 of a 5 s cycle |

The roller model adds four passive wheel joints to the 14 driven joints. Initial base height is 0.1385 m, wheel axle friction is 0.003 and both policies use action scale 0.8. The third command component represents heading error in radians. Walking uses angular velocity in rad/s.

### Action transitions and recovery

During actions and recovery, the controller ignores additional motion and action requests without queuing them. Space or `s` clears the target while the action finishes. Use `y` to rise from a seated hold. Use `q` or close the window to exit immediately.

After a one-shot action or rise, the base policy runs at zero command for 2 s. Wait for `idle` before the next request. During actions, seated holds and recovery, the monitor allows deliberate tilting and ground contact and records peak tilt and contact steps. Invalid physics, MuJoCo warnings or missing samples stop execution immediately. At the recovery deadline, head or torso contact or tilt above 45° fails the check. Normal fall detection then resumes.

```sh
python policy_demo.py --policy all
python policy_demo.py --policy sitstand
python policy_demo.py --policy crouch
```

Each policy starts independently with its matching model. Kick demos include the ball. Any failed demo returns a nonzero exit code. See the [nine policy runs](policy-verification.json) and [windowed action traces](policy-keyboard-verification.json).

`completed_windows` records elapsed action windows. The demos check execution and upright recovery. They leave `action_success_verified` false because they do not measure ball impact, object pickup or a complete roll. The reach scene contains no object or simulated grasp.

## Debugging with PyCharm on macOS

For headless debugging, point a Python Debug configuration at `sequence.py` with `examples/microduck` as the working directory and its virtual environment as the interpreter. For an interactive session, use a local Python Debug Server so `mjpython` owns the window.

1. Set the interpreter to `examples/microduck/.venv/bin/python`. Open **Run → Edit Configurations → + → Python Debug Server**. Name it `MicroDuck Debug`, set the host to `127.0.0.1` and the port to `5678`. Enable **Suspend after connect**, disable console redirection and leave path mappings empty when both processes use the same checkout.
2. In **Update your script**, copy the version constraint supplied by PyCharm. Replace `VERSION_FROM_PYCHARM` below and use `==` if the IDE specifies it. Run from `examples/microduck`.

```sh
.venv/bin/python -m pip install "pydevd-pycharm~=VERSION_FROM_PYCHARM"
.venv/bin/python -m pip show pydevd-pycharm
.venv/bin/python -c "import pydevd_pycharm; print(pydevd_pycharm.__file__)"
```

3. Start **Debug** in PyCharm, wait for the server to listen and run one of the following commands from a terminal.

```sh
.venv/bin/mjpython keyboard.py --pycharm-debug
.venv/bin/mjpython keyboard.py --mode roller --pycharm-debug
.venv/bin/mjpython keyboard.py --pycharm-debug 6789
```

The last command selects a custom port. The debugger suspends before runtime and window creation. Add breakpoints at `Runtime(...)` in `keyboard.py` or `step()` in `runtime.py`, then choose **Resume Program**. Type commands in the launching terminal. Breakpoints pause the control loop. Omit `--pycharm-debug` to run normally.

If connection fails, check the server, port, local TCP permissions and the [debug package version](https://www.jetbrains.com/help/pycharm/run-debug-configuration-python-remote-debug.html). The optional debugger must match the IDE after upgrades. Check that your IDE provides Python Debug Server and launch the viewer from a terminal with a TTY.

## Motion sequence

`python sequence.py > sequence-result.json` records three runs from the same initial state with seed 0. The sequence always uses the walking model and strict fall checks.

| Stage | Acceptance criteria |
| --- | --- |
| Initial stand | Stay within 0.05 m and 10° of the starting pose for 5 s |
| Forward | Request 0.3 m/s. Switch at 0.3 m and require 0.2–0.4 m within 10 s |
| Turn left | Request 1.2 rad/s. Switch at 90° and require 75–105° within 10 s |
| Decelerate | Hold a zero motion command for 3 s |
| Final stand | Measure from a new starting pose for 5 s with the same standing limits |

Forward displacement is projected onto the heading at stage start. Leftward displacement is reported separately. Yaw is unwrapped across ±180° with positive angles to the left. Contact, tilt and standing limits are checked every 5 ms. Handoffs use measured state every 20 ms. Integer physics steps make the 10 s deadline inclusive. Returning inside a limit after crossing it still counts as failure.

Head or torso ground contact at distance ≤0 fails immediately. Foot contact is allowed. Tilt above 45° for at least 0.2 s also fails. Timing begins at the first high sample and resets at or below 45°. Invalid state, timeout or interruption stops the group with a nonzero exit code.

All three [MuJoCo 4 runs](sequence-verification.json) matched. The robot advanced 0.30070 m in 3.34 s and turned 90.6877° in 2.74 s. Peak displacement and yaw deviation were 3.601 mm and 1.5936° during the initial stand, then 0.828 mm and 0.1692° during the final stand. These measurements cover fixed conditions only.

For a shorter check, `python smoke.py` repeats 5 s of zero command and 5 s at a requested 0.1 m/s three times. It compares `qpos` and `qvel` with tolerance `1e-10`. See the [closed-loop report](verification.json).

## Assets and troubleshooting

[assets.lock.json](assets.lock.json) pins the XML files, meshes, nine policies and licenses by source and SHA-256. The ignored `.cache/` directory is relative to the script. Only `prepare` downloads assets. It reuses verified files and checks replacements in temporary files before installing them. Regular runs verify local assets and never download substitutes.

```sh
python assets.py verify
python assets.py prepare --cache /path/to/microduck-cache
python sequence.py --cache /path/to/microduck-cache
```

- For missing assets or checksum errors, check GitHub and Hugging Face connectivity and rerun `python assets.py prepare`. Use absolute paths for custom caches.
- For dependency or BAM revision errors, reinstall `requirements.txt` in a fresh Python 3.12 environment. BAM requires the pinned Git commit.
- For policy mismatches, verify the observation layout, joint order and model against the locked files.
- An invalid physics state fails the run. Headless checks need no window, display server or background socket.

## Runtime and physics

[runtime.py](runtime.py) exposes `Runtime(cache, seed)`, `reset()`, `step([vx, vy, yaw_rate])` and `snapshot()`. Each 50 Hz control step advances four 5 ms physics steps. An optional observer receives the runtime after each physics step. Exceptions stop the remaining substeps.

Walking command bounds are ±0.5 m/s forward, ±0.3 m/s lateral and ±1.5 rad/s yaw. The controller clears the twist and selects standing at command norms ≤0.05. Higher norms select walking.

The model keeps its free base, gravity and collisions. Reset rebuilds MuJoCo and BAM to clear friction and controller history. Walking starts at 0.125 m with identity orientation, the reference pose and zero velocity. There is no warm-up or pose correction during motion. Recovery uses policies and motor torques.

Use `Runtime(..., mode="roller")` or `Runtime(..., ball=True)` for the other scenes. [behaviors.py](behaviors.py) handles requests, phase encoding, deadlines and recovery. Follow `keyboard.py` → `Behaviors.step()` → `Runtime.step_policy()` for explicit actions. `Runtime.step()` chooses the base policy automatically.

The BAM XL330 M6 torque model uses 7.4 V, firmware P gain 200, voltage drop 0.1 V/Nm, minimum voltage 6 V, no firmware current limit, the upstream inertia and rigid friction constraints. Substituting a PD controller changes the physical contract.

[contract.json](contract.json) records dependency versions, observation slices, reference pose, measurements and collision mappings. The weights normalize observations internally. Head collision geometry belongs to `jaw_soft` and torso geometry to `trunk_base`. The sequence monitor distinguishes their ground contacts from foot contacts. Raw runtime snapshots leave `fall_verdict` unimplemented. Use the sequence report for fall checks. Rewards, training, randomization and hardware control are outside this example.

## Regression checks

Prepare assets before testing. The real-model tests require the locked assets.

```sh
python -m pip install pytest==8.4.2
python -m pytest -q tests
```

The recorded environment used Python 3.12.12, NumPy 2.4.4, MuJoCo 4.0.0, ONNX Runtime 1.23.2 with CPUExecutionProvider and BAM 1.0.1. Tests cover asset errors, command validation, atomic updates, joint semantics, exact stepping, repeatable resets, contacts, thresholds, timeouts and latched failures.

The [walking trace](keyboard-verification.json) and [action traces](policy-keyboard-verification.json) use the original key schedules replayed through a pseudo-terminal with a native passive viewer. Recording skipped wall-clock sleeps and preserved the physics timestep. Headless replay matched every trajectory hash over the full sequence of `qpos` and `qvel` samples. Exact trace comparisons run only on macOS arm64.

The [offline checks](offline-verification.json) blocked networking for the test processes and their children. After installing dependencies and preparing assets, run these optional checks on macOS without the debugger.

```sh
sandbox-exec -p '(version 1)(allow default)(deny network*)' python sequence.py
sandbox-exec -p '(version 1)(allow default)(deny network*)' mjpython keyboard.py
```

`mjpython tests/gui_close_smoke.py` opens a native window and calls `viewer.close()` after about one second. Separate tests cover quit, startup failure and terminal restoration. The native close button was not clicked automatically.

## Sources and licenses

- [Pollen Robotics simulation](https://github.com/pollen-robotics/microduck_rl/tree/29e887ecfbf5d37144759e5a9f8a176dfb83d547), Apache-2.0. The synchronous runtime adapts the pose and actuator configuration from `scripts/infer_policy.py`.
- [Official weights](https://huggingface.co/pollen-robotics/microduck-policies/tree/088524a64e2557dc453256b6071dbb9d23888802), Apache-2.0 as declared separately in the cached policy README.
- [Rhoban BAM](https://github.com/Rhoban/bam/tree/62bd8ce12154340be97e06f7f41a0ca8f116d967), Apache-2.0, copyright Marc Duclusaud & Grégoire Passault. The revision follows the upstream simulation lock.

See [LICENSE-Apache-2.0](LICENSE-Apache-2.0). Each asset retains its own license. Recheck control semantics and regenerate the reports whenever a pinned revision changes.
