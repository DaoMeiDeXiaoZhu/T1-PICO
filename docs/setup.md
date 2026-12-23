# 在新电脑配置 T1-PICO

运行分为三个部分。PICO 的上游管理器提供人体姿态，SONIC 控制器运行三份 ONNX，T1 仿真适配器在 MuJoCo 中推进物理。权重和外部依赖均留在本机。

## 一、准备依赖

验证用电脑为 Linux x86-64、RTX 5090。现有运行环境使用 Python 3.10、MuJoCo 3.17.0、NumPy 1.26.4、Pinocchio 2.7.0、CycloneDDS Python 0.10.2、TensorRT 10.13、CUDA 13 运行库和 ONNX Runtime 1.16.3。新机器上重新编译控制器时请按实际动态链接依赖配置。

桌面需要图形显示、用户级 systemd、Bash、iproute2、procps 和 util-linux。从文件管理器启动还需要 gnome-terminal。请先安装 [XRoboToolkit PC Service](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases)，确认可执行文件为 `/opt/apps/roboticsservice/RoboticsServiceProcess`。按[配套版本的 PICO 说明](https://github.com/NVlabs/GR00T-WholeBodyControl/blob/1e1ec4f5f27e6c3e03048f693bd7c60cce04afda/docs/source/getting_started/vr_teleop_setup.md)配置头显应用、手柄和脚部追踪器。

在 T1-PICO 目录外准备上游环境。以下示例使用同级目录。安装前请阅读[上游部署说明](https://github.com/NVlabs/GR00T-WholeBodyControl/blob/1e1ec4f5f27e6c3e03048f693bd7c60cce04afda/docs/source/getting_started/installation_deploy.md)，上游安装脚本会下载软件并修改系统依赖。

```bash
# 从 T1-PICO 根目录开始
GIT_LFS_SKIP_SMUDGE=1 git clone https://github.com/NVlabs/GR00T-WholeBodyControl.git ../GR00T-WholeBodyControl
cd ../GR00T-WholeBodyControl
git lfs install --local
GIT_LFS_SKIP_SMUDGE=1 git checkout 1e1ec4f5f27e6c3e03048f693bd7c60cce04afda
git lfs pull --include="gear_sonic/data/**,gear_sonic_deploy/thirdparty/**,gear_sonic_deploy/reference/example/squat_001__A359/**,external_dependencies/**"
bash install_scripts/install_pico.sh
cd gear_sonic_deploy
bash scripts/install_deps.sh
source scripts/setup_env.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target g1_deploy_onnx_ref -j 4
ldd target/release/g1_deploy_onnx_ref
cd ../../T1-PICO
```

确认 `ldd` 没有 `not found`。若库装在其他位置，启动前请在同一终端载入上游环境，或调整 [env.sh](../src/sonic_add56/env.sh)。控制器需要 Linux 动态库，直接复制另一台电脑的 TensorRT 引擎可能无法加载。管理器、DDS Python 绑定和人体参考数据从外部上游目录读取。无需启动额外的机器人仿真程序。

## 二、准备文件并校验

| 文件 | 获取方法 | 配置后的相对路径 |
|---|---|---|
| `model_encoder.onnx` | T1 add56 导出，向模型提供者获取 | `checkpoints/T1_l3/add56/model_encoder.onnx` |
| `model_decoder.onnx` | 与编码器相同版本的 T1 add56 导出 | `checkpoints/T1_l3/add56/model_decoder.onnx` |
| `planner_sonic.onnx` | [NVIDIA GEAR-SONIC](https://huggingface.co/nvidia/GEAR-SONIC) 中的同名 V2 规划器 | `runtime/planner/target_vel/V2/planner_sonic.onnx` |

两份 T1 文件放在同一个来源目录。下列命令中，第一项是构建好的上游仓库，第二项是 T1 文件所在目录，第三项为规划器文件本身。

```bash
python3 tools/prepare.py \
  --upstream ../GR00T-WholeBodyControl \
  --weights /path/to/add56 \
  --planner /path/to/planner_sonic.onnx
./启动_T1_PICO.sh --check
```

- Python 默认取上游的 `.venv_teleop/bin/python`。使用自建环境时可追加 `--python /path/to/venv/bin/python`，该解释器应能导入 XRoboToolkit、MuJoCo 和上游所需 Python 包。
- 规划器已在上游 `gear_sonic_deploy/planner/target_vel/V2/` 时可省略 `--planner`。保持运行路径中的 **V2**，上游按路径判断版本。
- 预期散列见 [T1 文件清单](../checkpoints/T1_l3/add56/weights.sha256) 和 [运行时清单](../runtime.sha256)。准备程序会拒绝不匹配文件及未下载的 Git LFS 指针。请核对文件版本，不要直接改写散列。
- 本仓库提供站姿、关节变换、控制参数、T1 MJCF 和网格。它们需要和上述权重配套。运行时无需 `.pt`。请在运行前确保本地有约 2 GiB 空间用于部署文件和生成的引擎，安装上游环境还需额外空间。
- 配置完成后保留上游目录及 Python 解释器。更换依赖路径前先退出会话，将本地 `runtime/` 移到别处备份，再重新运行配置命令。

## 三、完成现场验证

回到仓库根目录，执行 `./启动_T1_PICO.sh`。PC Service 默认检查 60061 端口，PICO 和策略从 15566 起选择一对空闲端口。桌面窗口出现后，依照[接管说明](../README.md#接管和退出)操作。

建议依次验证三件事。

1. 静止站立时，T1 双脚着地，控制终端收到规划器初始化消息。
2. 进入全身跟随，缓慢抬起一只手并放下，观察左右方向和回位。再缓慢屈膝，确认躯干和腿部共同运动。
3. 切回规划器后确认能恢复站立，按 Ctrl+C 结束。若没有跟随，先核对 `pico.log` 的模式和 `policy.log` 的 SMPL 消息，再检查 `sim.log` 的时钟和跌倒记录。

已验证的是在现有本机环境中加载私有权重、使用录制的 PICO 身体姿态并模拟按键完成短时无窗口闭环。新机器安装、真实头显传输和长时间稳定性仍需在现场复核。
