# ROS 2 Humble / Ubuntu 22.04 迁移方案

## 结论

当前 ROS 1 Noetic 工作空间不能直接在 ROS 2 下重新编译。TD3 网络和奖励函数可以复用，但 ROS 节点、服务、TF、参数、launch、Nav2 插件及 Gazebo 控制接口需要迁移。建议保留现有 `robot_ws` 作为实验基线，在新的 `robot_ws_ros2` 中并行移植，不要直接覆盖。

Ubuntu 22.04 的匹配版本是 ROS 2 Humble，官方支持期到 2027 年 5 月。默认建议使用 Gazebo Fortress + `ros_gz`；为了先验证算法，也可以短期使用 Gazebo Classic，但 Classic 已停止维护。

## 1. 安装目标环境

把 `ros2_migration` 目录复制到 Ubuntu 22.04，然后执行：

```bash
chmod +x ros2_migration/bootstrap_ubuntu22_humble.sh
SIM_BACKEND=fortress ./ros2_migration/bootstrap_ubuntu22_humble.sh
```

若要先复用现有 URDF 中的 Gazebo Classic 插件：

```bash
SIM_BACKEND=classic ./ros2_migration/bootstrap_ubuntu22_humble.sh
```

不要在 ROS 2 Humble 中继续使用当前 Python 3.8 Conda 环境。Humble 的 `rclpy` 对应 Ubuntu 22.04 系统 Python 3.10；安装脚本创建带 `--system-site-packages` 的 Python 3.10 venv，并安装兼容的 PyTorch。

## 2. 推荐的新工作空间结构

```text
robot_ws_ros2/
├── src/
│   ├── robot_description/          # URDF、meshes、robot_state_publisher
│   ├── robot_simulation/           # Gazebo world、spawn、ros_gz bridge
│   ├── td3_navigation_interfaces/  # DrlVelocity.srv
│   ├── td3_navigation_py/          # 训练环境、Actor推理节点
│   ├── td3_nav2_controller/        # Nav2 Controller 插件
│   └── robot_bringup/              # Nav2/SLAM/定位 Python launch
└── .venv/
```

把算法代码和 ROS 适配层分开。`Actor`、`Critic`、ReplayBuffer、奖励计算应成为纯 Python 模块，不能在 import 时启动 ROS、Gazebo 或创建全局节点，这样才能写单元测试并支持并行训练。

## 3. 接口对应关系

| ROS 1 当前实现 | ROS 2 Humble 目标实现 |
|---|---|
| `rospy` | `rclpy` + `Node` + executor |
| `roscpp` | `rclcpp` |
| `catkin_make` | `colcon build --symlink-install` |
| `CMakeLists.txt` catkin | `ament_cmake` / `ament_python` |
| `tf::TransformListener` | `tf2_ros::Buffer` + `TransformListener` |
| 全局参数服务器 | 每个节点 `declare_parameter()` |
| XML roslaunch | Python `*.launch.py` |
| `move_base` | Nav2 bringup + lifecycle nodes |
| `nav_core::BaseLocalPlanner` | `nav2_core::Controller` 插件 |
| `global_planner/GlobalPlanner` | NavFn 或 SmacPlanner2D |
| `/cmd_vel` | `/cmd_vel`，由 Nav2 Controller Server 管理 |
| 自定义 `srvmsgs.srv` | 独立 interfaces 包的 `DrlVelocity.srv` |
| `/scan` 普通订阅 | SensorDataQoS / best-effort QoS |
| `ROS_MASTER_URI` | `ROS_DOMAIN_ID`，无 roscore |
| Gazebo Classic 服务 | Fortress world control/set-pose 服务或 `ros_gz` bridge |

## 4. 分阶段迁移顺序

### 阶段 A：先迁训练端

1. 创建 `td3_navigation_interfaces`，定义请求目标坐标、响应线速度和角速度。
2. 把 `lidar_env.py` 改成 `rclpy.node.Node`；订阅 `/scan` 和 `/odom` 时使用传感器 QoS。
3. 去掉 `rospy.ServiceProxy`。Fortress 中通过 `/world/<world>/control` 控制暂停/重置，通过 set-pose 服务重置机器人。
4. 每个训练实例设置不同的 `ROS_DOMAIN_ID` 和 Gazebo partition，避免并行环境互相发现。
5. 保持24维状态、动作缩放和奖励函数不变，先验证同一模型能够收敛。

### 阶段 B：迁移部署推理

1. 把 `move_srv.py` 改为 `rclpy` 服务节点。
2. Actor 网络继续加载 `state_dict`；ROS 1 保存的纯 PyTorch权重通常可以被新 PyTorch加载，但必须验证键名和输入维度。
3. 加载模型后运行固定输入回归测试，比较 ROS 1/ROS 2 输出误差。

### 阶段 C：接入 Nav2

推荐把混合策略实现成 `nav2_core::Controller` C++ 插件，而不是额外节点直接抢占 `/cmd_vel`：

1. 普通路径段使用当前曲率预瞄控制。
2. 连续检测到障碍后调用 TD3 推理服务。
3. 临时目标安全后回到全局路径。
4. 使用 Nav2 lifecycle、costmap API 和 Controller Server 的速度输出。
5. 在 Behavior Tree 中保留恢复、清图和重新规划动作。

### 阶段 D：定位与仿真

- 已知地图实验：Nav2 + AMCL。
- 在线建图：优先 SLAM Toolbox；如论文必须保持一致，也可使用 ROS 2 Cartographer。
- Fortress：把 `libgazebo_ros_*` 插件替换为 Gazebo systems，并为 `/scan`、`/odom`、`/cmd_vel`、`/tf` 配置 `ros_gz_bridge`。
- 第一轮算法对齐可用 Gazebo Classic 减少改动，但最终长期版本应迁到 Fortress。

## 5. 验收门槛

迁移不是以“能启动”为完成标准，至少应通过：

1. `/scan` 扇区化后与 ROS 1 同一帧数据逐项一致；
2. 相同状态输入时 Actor 输出误差小于 `1e-5`；
3. 相同场景和随机种子下，初始位姿、目标和奖励序列可复现；
4. Nav2 控制频率稳定，无多个节点同时发布速度；
5. Ctrl-C 或 lifecycle shutdown 后没有 Gazebo、Python、DDS 残留进程；
6. 分别报告 AMCL 与在线 SLAM 的成功率、碰撞率、时间和路径长度。

## 6. 不建议的做法

- 不要把 ROS 1 `build/`、`devel/` 或 Conda 目录复制到 Ubuntu 22.04。
- 不要同时 source ROS 1 Noetic 和 ROS 2 Humble 到同一个终端。
- 不要一开始同时改 ROS API、Gazebo 后端、奖励函数和网络结构，否则结果无法归因。
- 不要用 ROS1 bridge 作为最终训练架构；它只适合短期接口过渡。
