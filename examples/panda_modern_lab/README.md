# MOTION LAB 07 · Panda 操作实验室

先看 [全景](renders/overview.png)、[主视图](renders/hero.png) 和 [接触特写](renders/contact.png)。这是一间开敞式仿真实验室，前侧和顶部开放，便于观察。世界坐标 Z 轴向上，长度单位为米。

![Panda 操作实验室的 Studio 实时画面](renders/studio.png)

## 打开工程

- `panda_lab.blend` 为 Blender 5.2.1 的完整可编辑工程，含 Panda、试块、6 台相机、灯光和打包贴图。使用材质预览查看真实材质。机械臂按 ready 位姿拆分为独立网格，关节控制在 MuJoCo 中完成。
- `laboratory.blend` 为环境建模源文件。带 mj_role 的物体导出为静态碰撞体或可视模型。工作台高度 0.86 米，Panda 固定安装在 (-0.32, 0, 0.86)。
- `panda_lab.glb` 为嵌入贴图的静态展示模型。Filament 采用独立的方向光与环境光。屏幕波形为模拟装饰，托盘零件固定。
- 按[软件依赖说明](../../README.md#software-requirements)安装 MuJoCo 和 Studio 4.0.0。macOS 下双击 [open_studio.command](open_studio.command)，窗口以 `ready` 姿态和 `hero` 相机暂停打开。点击 **Run** 开始仿真。启动器使用本仓库的脚本，可用 `MUJOCO_STUDIO_PYTHON` 指定 Python 解释器路径。
- [scene.studio.xml](scene.studio.xml) 供 Studio 实时交互使用，含 Blender 装饰和两套材质的颜色、粗糙度和法线贴图。静态装饰不参与碰撞。请保留 `studio/`、`environment/`、`robot.xml` 和 Panda 资源。原生窗口的灯光和离线预览有差异。
- [scene.xml](scene.xml) 保持原样，供训练、基线验证和经典 Viewer 使用。两个文件都需要显式加载 `ready`。原始物理模型发生变化后要重新导出并验证 Studio 版本。

在实验室目录内也可以直接启动。第一条命令打开窗口，后两条命令在另一个终端的同一目录中运行。

```bash
python3 ../../skills/mujoco/scripts/mujoco_viewer.py scene.studio.xml --backend studio --key ready --camera hero --paused
python3 ../../skills/mujoco/scripts/mujoco_cli.py --scene scene.studio.xml info
python3 ../../skills/mujoco/scripts/mujoco_cli.py --scene scene.studio.xml resume
```

兼容模式使用 `python3 ../../skills/mujoco/scripts/mujoco_viewer.py scene.xml --backend classic --key ready`。

用 Blender 打开 `laboratory.blend`，运行 `tools/studio_lab.py` 可重建装饰网格和 Studio XML。贴图来自 `materials/{wood,concrete}/{color,roughness,normal}.jpg`，无缩放转存为 `studio/<目录名>_<贴图名>.png`。用 Python 3.12.12 运行 `python3 tools/validate_studio.py` 在增强场景上复测下方的碰撞项目，并与原记录对比。

## 复测碰撞

推荐 Python 3.12、MuJoCo 4.0.0、NumPy 2.4.4、SciPy 1.18.1。无需启动图形界面。不要使用 Python 的 -O 模式，检查中使用了断言。

```bash
python3 tools/mujoco_scene_check.py scene.xml --key ready
python3 tools/validate.py
python3 tools/validate_studio.py
```

- 初始接触数为零。执行器微动测试运行两轮，每轮 800 步。相同版本内的最大状态差为 0。
- 独立测试把 50 毫米、75 克的自由试块分别从台面和地板上方 61 毫米处释放，各仿真 500 步。两者都在第 57 步首次接触并稳定落在对应表面。
- 双指接近台面测试在首次接触时停止。推动测试用关节执行器和夹爪控制输入推进 3150 步，完整过程不改写物体位姿。试块接触使用较硬的软接触参数，详见 training_contract.json。MuJoCo 4.0.0 下 X 向位移为 105.97 毫米，最大瞬时接触穿入量为 0.654 毫米。3.7.0 下分别为 107.72 毫米和 0.472 毫米。
- `contact.json` 记录 4.0.0 第 1876 步，`renders/push.png` 与 `renders/contact.png` 来自该状态。`validation.json` 和 `validation-3.7.json` 按版本记录测量结果。复测只检查行为范围，跨版本数值会变化。

验证范围为基础场景及上述工况。环境碰撞用定向包围盒近似，托盘内零件共用一个代理。Panda 沿用原模型的自碰撞策略。未遍历所有关节组合，未验证抓取、搬运或真机操作，也没有训练策略。

## 资产与建模

- 背景墙在 MOTION LAB 标题下方展示 [github.com/coolbeevip/mujoco-skills](https://github.com/coolbeevip/mujoco-skills)。浅灰色网址和图标为 5 毫米厚的独立装饰网格，不参与碰撞。制作脚本为 [tools/wall_sign.py](tools/wall_sign.py)，由 tools/lab.py 调用。使用 [GitHub Octicons 的 mark-github-24](https://github.com/primer/octicons/blob/main/icons/mark-github-24.svg)，附 [MIT 许可证](tools/OCTICONS-LICENSE)。

- [MuJoCo Menagerie · Franka Emika Panda](https://github.com/google-deepmind/mujoco_menagerie/tree/0b8773ab17a2472e819ac366cd9f73d4df352435/franka_emika_panda) 许可证见 [panda/LICENSE](panda/LICENSE)。原始目录保留。派生的 robot.xml 调整资源路径、基座安装、TCP 和指尖名称，关键帧移动到主场景。展示模型加深黑色部件以提高对比度。
- 木饰面来自 [Poly Haven Wood Table 001](https://polyhaven.com/a/wood_table_001)，地面来自 [ambientCG Concrete034](https://ambientcg.com/view?id=Concrete034)。两套均使用 1K 颜色、OpenGL 法线和粗糙度贴图。来源及文件校验值见各自的 source.json。

## 重建与渲染

只在副本中重建。先把副本中的 environment、laboratory.blend、panda_lab.blend 和已有的输出另存。使用 Blender 5.2、Node.js 18+ 和支持 WebGL 2 的 Chrome。macOS 可以设置 shell 变量 BLENDER 指向 Blender.app/Contents/MacOS/Blender。

```bash
BLENDER=/Applications/Blender.app/Contents/MacOS/Blender
"$BLENDER" -b --factory-startup --disable-autoexec --python-exit-code 1 --python tools/lab.py
python3 tools/assemble.py build
"$BLENDER" -b --factory-startup --disable-autoexec --python-exit-code 1 laboratory.blend --python tools/finish.py -- build
npm ci --prefix tools/filament --ignore-scripts
node tools/filament/render.cjs build/job.json
python3 tools/validate.py --record
python3 tools/contact_view.py push
"$BLENDER" -b --factory-startup --disable-autoexec --python-exit-code 1 laboratory.blend --python tools/finish.py -- push
node tools/filament/render.cjs push/job.json
```

修改现有环境时，第一条 Blender 命令可换成从编辑后的 laboratory.blend 运行 tools/blender_to_mjcf.py 并传入 `-- --out-dir environment`。修改后重新验证。
