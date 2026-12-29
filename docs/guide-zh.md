# TD3 引导 TEB 与混合导航训练指南

当前分支新增 `td3-teb` 模式。TD3 根据激光与路径信息提出让行或绕行、横向偏移、回轨距离。规则层检查候选点并限制切换，TEB 负责生成速度指令。原版 `drl` 仍然直接输出速度，两个模式的网络结构和模型文件不同。

小车在 Gazebo 仓库里按全局路径行驶。当前方通道被挡住时，控制器沿原路径寻找障碍物后方的回归点，让 TD3 根据二维激光和里程计给出局部速度。靠近回归点后，小车恢复路径跟踪，抵达终点后原地调整朝向。

[融合控制器](../src/drl_navigator/src/navigation_controller.cpp) · [训练环境](../src/TD3/lidar_env.py) · [历史训练数据](../experiments/legacy/README.md)

下文的训练、TEB 和混合导航均使用[四轮小车](../src/my_robot_gazebo/urdf/my_robot.urdf.xacro)。要单独查看原版 TD3 的两驱动轮、后万向轮小车，请打开 [Pioneer 3-DX 独立演示](../models/td3_pioneer3dx)。两套模型无需切换配置。

## 第一次运行

推荐使用 Ubuntu 20.04、ROS Noetic、Gazebo Classic 和 Python 3.8。先运行无需权重的 TEB 对照组。安装脚本会使用 sudo 安装系统依赖并创建或更新 Conda 环境 `ros_drl`。

```bash
git clone --branch feature/td3-guided-teb https://github.com/userjia123/td3-hybrid-navigation.git
cd td3-hybrid-navigation
CARTOGRAPHER_MODE=none ./scripts/bootstrap_ubuntu20_noetic.sh
source scripts/setup_env.sh
./scripts/smoke_test.sh
./scripts/run_navigation.sh teb amcl
```

在 RViz 检查激光和地图是否对齐。小车初始位置在仓库中心，车头朝向 x 轴正方向。用 **2D Pose Estimate** 修正初始位姿，再用 **2D Nav Goal** 在通道中设置目标。可先选 `(3, 0)` 附近的空地。切换模式前先关闭本次仿真。

如果已经配好依赖，只需执行 `./scripts/build_workspace.sh` 和 `source scripts/setup_env.sh`。使用独立编译的 Cartographer 时，先把 `CARTOGRAPHER_SETUP` 指向对应的 `setup.bash`。安装了 Cartographer 的环境可以将导航命令中的 `amcl` 改为 `cartographer`。

## 融合方法

[独立导航入口](../src/nav_global_planner/launch/drl_navigator_standalone.launch)采用状态机在几何跟踪和学习策略之间切换。TEB 由[另一个入口](../src/nav_global_planner/launch/drl_navigator_movebase.launch)单独运行，作为对照组。

| 阶段 | 处理方式 | 默认条件 |
| --- | --- | --- |
| 等待路径 | 收到代价地图和非空路径后定位最近路径点 | 控制循环 10 Hz |
| 跟踪 | 转换前视点到车体坐标系，根据曲率调速 | 沿路径前视 0.50 m |
| 判断阻挡 | 从当前路径索引向前检查栅格代价 | 检查 1.20 m，代价 ≥ 70 或未知，连续 3 个控制周期 |
| 选回归点 | 从首个障碍处沿原路径向后搜索 | 代价 ≤ 25，累计低代价路径长度 ≥ 0.40 m |
| TD3 避障 | 向 `DRLforSpeed` 发送回归点在 `base_footprint` 下的坐标 | 距回归点 ≤ 0.30 m 时恢复跟踪 |
| 终点调整 | 先停下，再按路径末端的偏航误差原地旋转 | 距终点 ≤ 0.30 m，偏航误差 ≤ 0.10 rad 后停止 |

例如，直行通道里临时出现一个箱子，控制器会检查箱子后面的路径能否作为回归目标。找到目标后，TD3 决定如何绕行。机器人回到原路径附近后，几何控制器继续负责剩余路段。

路径进度与转向前视点分开计算。刚收到路径时先定位最近点，之后只在前方一小段路径中根据车体位姿更新进度。障碍检测从这个位置开始。0.50 m 前视点只用于转向计算。如果每个控制周期都把前视点当成新的进度，检测窗口会比小车移动得快，漏掉后来横穿的障碍。

**仿真边界**　默认模式找不到回归点时可能继续跟踪。激光最小距离小于 0.25 m 时，服务可返回碰撞标志，控制器会发送 −0.05 m/s 的后退速度，尚未单独检查后方净空。请在仿真中验证这些情况。

## 动态横穿实验

重新编译工作空间后运行以下命令。每轮使用新的输出目录，增加 `--gui` 可以打开 Gazebo 和 RViz。前两组需要已有的二维激光权重。

```bash
source scripts/setup_env.sh
python3 scripts/dynamic_crossing.py drl /tmp/hybrid-01
python3 scripts/dynamic_crossing.py guarded /tmp/guarded-01
python3 scripts/dynamic_crossing.py teb /tmp/teb-01
```

小车从原点开往 (3.60, 0) m。首次规划后，半径 0.18 m 的圆柱在 x = 2.45 m 处，以 0.14 m/s 从 y = −0.90 m 横穿到 +0.90 m。脚本只移动圆柱，小车依靠 Gazebo 传感器和导航节点闭环控制。

- `drl` 采用原来的回归条件。核对 `summary.json` 的 `1 → 2`、`actions.json` 的网络输出和 `commands.json` 的实际速度指令。碰撞风险触发的后退由规则给出，不计入网络输出。
- `guarded` 是单独的保护实验，默认关闭。若回归点相对方位角绝对值超过 1 rad，小车停车进入状态 5。连续两张新的代价地图都显示前方原路径无阻挡，且到前视点的连线代价合格，才恢复几何跟踪。持续阻塞可能一直等待。该模式下确认阻挡却找不到安全回归点时也停车。
- `teb` 由 move_base 周期性重规划，TEB 优化带时间信息的局部轨迹。本配置使用激光代价地图，没有额外向 TEB 输入圆柱速度。

状态 2 切回 1 代表控制权交还。单独检查 `trace.csv`，当世界坐标 x ≥ 2.85 m 且定位点到首次路径折线的距离 ≤ 0.10 m 时，记为通过后回轨。是否到达则按各组原有位置、朝向容差判断。接触传感器仅监测圆柱。

## TD3 引导 TEB 的训练与续训

先按上文完成编译。在本机短训两轮，验证 Gazebo 采样、网络更新和续训。两条训练命令分两次启动，第二条从第一轮保存的位置继续。

```bash
source scripts/setup_env.sh
./scripts/train_td3_teb.sh --run-dir guide_runs/smoke --episodes 1 --batch-size 8 --warmup 8 --device cpu --eval-every 0 --keep-trials
./scripts/train_td3_teb.sh --run-dir guide_runs/smoke --resume --episodes 2 --device cpu --eval-every 0 --keep-trials
./scripts/train_td3_teb.sh --eval-only guide_runs/smoke/actor.npz --run-dir guide_runs/eval --keep-trials
```

云端需具备完整 ROS Noetic、Gazebo Classic 和 TEB 环境。训练默认无界面，使用新目录开始正式训练，避免沿用短训的小批量参数。把输出放在持久化磁盘，按服务器实际挂载位置修改路径。

```bash
RUN="$HOME/td3-runs/aisle-v1"
./scripts/train_td3_teb.sh --run-dir "$RUN" --episodes 500 --device auto --eval-every 25
# 中断后继续到第 500 轮
./scripts/train_td3_teb.sh --run-dir "$RUN" --resume --episodes 500 --device auto --eval-every 25
```

默认环境安装 CPU 版 PyTorch。只有 PyTorch 能识别 CUDA 时，`--device auto` 才会用 GPU 更新网络。保留整个训练目录可恢复进度。部署只需下载 `best.npz` 或 `actor.npz`，使用 `./scripts/run_navigation.sh td3-teb amcl /path/to/best.npz` 启动。查看 `guide_actions.json` 中的动作、保护拦截和规则回退，分别核对 `via_points.json`、`teb_cmd.json` 和 `commands.json`。完整接口和指标见[训练说明](td3-teb.md)。

本地三轮短训后的[验证记录](../experiments/td3-teb/smoke.csv)中，三次占道绕行都由额外等待上限触发，TD3 提供了引导点。训练时应分别观察 `policy_starts`（模型主动发起）、`wait_limit_starts`（等待上限触发）、`motion_blocks`（移动保护拦截）。可用 `bash scripts/benchmark_rule_teb.sh /tmp/four-planners /path/to/best.npz` 运行含 TD3 引导的四组对照。

## 规则引导 TEB

编译并加载工作空间后，用 `./scripts/run_navigation.sh rule amcl` 启动，无需 TD3 权重。该模式保存首条全局路径，利用连续激光扫描估计障碍物的横向速度。横穿时先停车让行，持续占道时检查左右空间，给 TEB 发送绕行和回归引导点。TEB 计算速度，规则节点决定转发或停车。

以下两条命令分别测试持续横穿和中途停住。每次使用新的结果目录。

```bash
python3 scripts/dynamic_crossing.py rule /tmp/rule-cross-01 --long --timeout 45 --scenario cross
python3 scripts/dynamic_crossing.py rule /tmp/rule-stop-01 --long --timeout 45 --scenario stop
```

运行 `bash scripts/benchmark_rule_teb.sh /tmp/teb-comparison` 可完成三种控制方式的 18 轮对照和 1 轮空闲测试。长通道实验从 x = −2.45 m 出发，圆柱在 x = 0 处横穿。越障 0.40 m 后，横向偏差不超过 0.10 m、航向偏差不超过 15° 并持续 0.50 秒，才确认稳定回轨。确认时距终点至少 1 m 且随后连续跟踪至少 1 m，才计为提前回轨。参见[实测说明](../experiments/rule-teb/README.md)和[逐轮记录](../experiments/rule-teb/comparison.csv)。

## TD3 的输入和输出

[训练端](../src/TD3/lidar_env.py)与[推理端](../src/drl_navigator/scripts/car_srvenv.py)都将全周激光划分为 20 个扇区，取每个扇区的最短距离，按 10 m 归一化。再加入目标距离、相对方位角、当前线速度和角速度，得到 24 维状态。

[Actor](../src/drl_navigator/scripts/move_srv.py)有两层隐藏层，分别为 800 和 600 个单元。两个输出经过 tanh 后，线速度映射到 0 至 0.4 m/s，角速度映射到 −0.6 至 0.6 rad/s。训练奖励在到达目标时为 +100，碰撞时为 −100，其余步骤计入距离变化、近障惩罚、动作变化、转向和时间成本。

## 训练与复现

```bash
./scripts/train_td3.sh
```

默认在 8.8 m × 8.8 m 的[紧凑仓库](../src/aws_robomaker_small_warehouse_world/worlds/compact_training_warehouse.world)中训练。起点和目标从九个通道点附近抽样。默认随机种子为 0，总步数为 100 万步。每累计 5,000 步，在回合边界执行 10 回合评估。记录和权重分别写入 `src/TD3/runs`、`src/TD3/results` 和 `src/TD3/pytorch_models`。

评估时和正常训练结束时，脚本会更新 `src/drl_navigator/scripts/models/TD3_lidar_actor.pth`。运行短测试前先备份要保留的权重。训练完成后运行

```bash
./scripts/run_navigation.sh drl amcl
```

可用 `tensorboard --logdir src/TD3/runs` 查看本次训练。仓库提供的[历史 CSV](../experiments/legacy/scalars.csv)来自不同训练阶段，旧 Velodyne 权重无法直接替代本版二维激光 Actor。短训权重仅适合验证流程。

复现实验时，固定地图、定位方式、机器人起点、目标位姿和障碍物出现时刻。每次记录权重标识、是否到达、碰撞次数、耗时、路径长度、最小净空以及终点位置和角度误差。将 AMCL 与 Cartographer 的结果分组统计。

## 目录与版本

- [drl_navigator](../src/drl_navigator) 提供独立控制器、推理服务和旧版局部规划插件。
- [nav_global_planner](../src/nav_global_planner) 提供导航入口、代价地图、定位参数和 RViz 配置。
- 训练、TEB 导航和混合导航均使用 [my_robot_gazebo](../src/my_robot_gazebo) 包中的[仿真小车模型](../src/my_robot_gazebo/urdf/my_robot.urdf.xacro)。
- [task_msgs](../src/task_msgs) 和 [task_executor](../src/task_executor) 提供可选的任务消息与调度功能。
- [ROS 2 迁移笔记](../ros2_migration/ROS2_MIGRATION.md) 说明接口和迁移步骤。当前可执行工程以 ROS 1 Noetic 为目标。

公开版使用配套的紧凑仓库和静态地图。原工作空间中依赖外部 `sim_env` 资源的旧场景未随仓库发布。使用 `python3 scripts/build_compact_map.py` 可从墙体和货架碰撞几何重新生成地图。原始代码采用 [MIT 许可](../LICENSE)，第三方来源见[许可说明](../THIRD_PARTY.md)。
