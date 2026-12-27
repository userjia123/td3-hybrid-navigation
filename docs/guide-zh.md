# TD3 混合导航与训练指南

小车在 Gazebo 仓库里按全局路径行驶。当前方通道被挡住时，控制器沿原路径寻找障碍物后方的回归点，让 TD3 根据二维激光和里程计给出局部速度。靠近回归点后，小车恢复路径跟踪，抵达终点后原地调整朝向。

[融合控制器](../src/drl_navigator/src/navigation_controller.cpp) · [训练环境](../src/TD3/lidar_env.py) · [历史训练数据](../experiments/legacy/README.md)

下文的训练、TEB 和混合导航均使用[四轮小车](../src/my_robot_gazebo/urdf/my_robot.urdf.xacro)。要单独查看原版 TD3 的两驱动轮、后万向轮小车，请打开 [Pioneer 3-DX 独立演示](../models/td3_pioneer3dx)。两套模型无需切换配置。

## 第一次运行

推荐使用 Ubuntu 20.04、ROS Noetic、Gazebo Classic 和 Python 3.8。先运行无需权重的 TEB 对照组。安装脚本会使用 sudo 安装系统依赖并创建或更新 Conda 环境 `ros_drl`。

```bash
git clone https://github.com/userjia123/td3-hybrid-navigation.git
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

**仿真边界**　当前实现沿路径索引推进前视点，急弯时需要检查前视点是否超前。找不到回归点时可能继续跟踪。激光最小距离小于 0.25 m 时，服务可返回碰撞标志，控制器会发送 −0.05 m/s 的后退速度，尚未单独检查后方净空。请在仿真中验证这些情况。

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

可用 `tensorboard --logdir src/TD3/runs` 查看本次训练。仓库提供的[历史 CSV](../experiments/legacy/scalars.csv)来自不同训练阶段，旧 Velodyne 权重无法直接替代本版二维激光 Actor。当前没有成对的 TEB 和 TD3 导航测试结果。

复现实验时，固定地图、定位方式、机器人起点、目标位姿和障碍物出现时刻。每次记录权重标识、是否到达、碰撞次数、耗时、路径长度、最小净空以及终点位置和角度误差。将 AMCL 与 Cartographer 的结果分组统计。

## 目录与版本

- [drl_navigator](../src/drl_navigator) 提供独立控制器、推理服务和旧版局部规划插件。
- [nav_global_planner](../src/nav_global_planner) 提供导航入口、代价地图、定位参数和 RViz 配置。
- 训练、TEB 导航和混合导航均使用 [my_robot_gazebo](../src/my_robot_gazebo) 包中的[仿真小车模型](../src/my_robot_gazebo/urdf/my_robot.urdf.xacro)。
- [task_msgs](../src/task_msgs) 和 [task_executor](../src/task_executor) 提供可选的任务消息与调度功能。
- [ROS 2 迁移笔记](../ros2_migration/ROS2_MIGRATION.md) 说明接口和迁移步骤。当前可执行工程以 ROS 1 Noetic 为目标。

公开版使用配套的紧凑仓库和静态地图。原工作空间中依赖外部 `sim_env` 资源的旧场景未随仓库发布。使用 `python3 scripts/build_compact_map.py` 可从墙体和货架碰撞几何重新生成地图。原始代码采用 [MIT 许可](../LICENSE)，第三方来源见[许可说明](../THIRD_PARTY.md)。
