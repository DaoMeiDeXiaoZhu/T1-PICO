# T1-PICO

用 PICO 头显、手柄和脚部追踪器控制 MuJoCo 里的 T1。操作者先自然站立，让步态规划器接管平衡，再用手柄切换到全身跟随。机器人使用 T1_l3 模型，身体 29 个关节，左右手各 7 个驱动。

[![操作者下蹲和起身，显示器里的 T1 同步跟随](docs/media/preview.gif)](docs/media/T1全身运控.mp4)

**[观看或下载《T1 全身运控》原片](https://raw.githubusercontent.com/DaoMeiDeXiaoZhu/T1-PICO/main/docs/media/T1%E5%85%A8%E8%BA%AB%E8%BF%90%E6%8E%A7.mp4)** · 约 27 秒 · 720p · 30 fps · HEVC。浏览器无法解码时请下载后用本地播放器打开。

本项目只运行本机 MuJoCo 仿真。控制器通过回环接口 `lo` 连接模拟机器人。请勿将该配置用于实体机器人。若要了解训练和动作重定向，请看 [T1-SONIC](https://github.com/DaoMeiDeXiaoZhu/T1-SONIC)。

## 先确认手里有哪些文件

| 已有条件 | 从哪里开始 |
|---|---|
| 有一套能运行的 T1 add56 遥操作目录 | 用下方的本机配置命令，可直接复用现有依赖 |
| 有 T1 add56 的编码器和解码器，准备在新电脑上运行 | 按[新电脑配置](docs/setup.md)构建上游控制器并安装 PICO 环境 |
| 只有此仓库 | 可以看代码、模型和演示。完整复现还需要从模型提供者获得匹配的两份 T1 ONNX |

仓库不提供神经网络权重。运行需要配套的 **T1 add56 编码器、解码器和 V2 规划器**。程序只检查运行所需的文件，不要求原始训练检查点。公共 SONIC 模型不能直接代替这对 T1 文件。

## 已有本地环境时快速启动

在 Linux 图形桌面打开终端。把下面的路径换成已有 T1 遥操作目录的实际位置，目录内应有 `src/sonic_add56` 和 `checkpoints/T1_l3/add56`。

```bash
git clone https://github.com/DaoMeiDeXiaoZhu/T1-PICO.git
cd T1-PICO
python3 tools/prepare.py --local "/path/to/T1遥操作"
./启动_T1_PICO.sh --check
./启动_T1_PICO.sh
```

配置工具校验并复制三份 ONNX 到本地，给上游运行库、Python 和参考动作建立软链接。请保留来源目录。运行日志和 TensorRT 引擎写入克隆目录。首次加载会生成引擎，请等控制终端出现单独一行 `Init Done`。

## 接管和退出

1. 让电脑与 PICO 在同一可信局域网。佩戴并校准腿部追踪器，打开 XRoboToolkit，连接电脑并启用 **Send Data**。脚本会启动或复用已安装的 PC Service。
2. 确认头显已发送身体姿态，双脚着地、自然站立。**同时按 A+B+X+Y，再松开**。初始身体朝向和姿态会参与校准。
3. 等 T1 站稳，按 **A+X** 进入全身跟随。先缓慢举手，再试下蹲。再次按 **A+X** 返回规划器。
4. 同时按 **A+B+X+Y** 可停止策略。回到启动终端按 **Ctrl+C** 结束本次会话。

## 判断链路是否正常

另开一个终端，进入仓库根目录后运行以下命令。

```bash
cd src/sonic_add56/logs
tail -F pico.log policy.log sim.log
```

| 阶段 | 应看到什么 | 如果停在这里 |
|---|---|---|
| 自检 | T1 站姿、关节、Pico SDK、SMPL 和消息编码检查通过 | 先按提示检查文件散列、动态库、PC Service 及上游资源 |
| 建立连接 | 管理器打印 `Manager controls` | 若一直显示 `waiting for body data`，检查校准、网络和 Send Data |
| 开始站立 | `OFF -> PLANNER`，随后 `Smooth handover` | 先确认手柄四键已同时按下并松开，再检查规划器是否初始化 |
| 全身跟随 | `PLANNER -> POSE` 和持续的 `Received SMPL action` | 检查头显是否持续发送全身数据，以及两端端口是否一致 |
| 仿真计时 | `T1 clock` 接近 1.00x，物理步长 5 ms | 查看长停顿和 GPU 负载。可用 `./启动_T1_PICO.sh --legacy-clock` 做计时对照 |

`--check` 不读取现场头显，也不启动实时策略。视频展示一次实际使用过程。是否在新机器上完成复现，应以模式切换、身体运动同步及物理站立表现共同判断。

## 代码入口

- [启动脚本](启动_T1_PICO.sh)负责校验、选端口、启动服务和退出清理。
- [PICO 发布器](src/sonic_add56/pico.sh)调用上游管理器，目标频率为 50 Hz。[策略入口](src/sonic_add56/policy.sh)连接本地规划器和 T1 编解码器。
- [T1 仿真适配](src/sonic_add56/t1_scene.py)加载 T1 模型，将实测状态变换到策略坐标，再把控制目标映射到 T1 做 PD 和力矩限幅。[站姿](robots/T1_l3/stance.json)按关节名对应。
- [双手驱动](src/t1_sim_hands.py)用于手指动作展示，指尖没有标定抓取接触。[仿真时钟](src/sonic_add56/t1_clock.py)将物理步进与界面渲染分开。

上游 [NVIDIA GR00T-WholeBodyControl](https://github.com/NVlabs/GR00T-WholeBodyControl/tree/1e1ec4f5f27e6c3e03048f693bd7c60cce04afda) 的控制器文件名和部分映射字段含有 G1。它们属于运行接口，管理器会从外部安装读取用于校准的参考骨架。仓库不包含 G1 独立遥操、G1 机器人目录或 Isaac Sim 场景。上游许可见 [LICENSE](LICENSE)，第三方软件、模型、资产和视频的使用请遵循各自授权。
