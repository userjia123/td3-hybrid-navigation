# Pioneer 3-DX · 原版 TD3 三轮小车

原版 Velodyne 实验使用左右差速驱动轮和一个后万向轮。驱动轮直径 180 mm，轮距 300 mm。可查看 [底盘网格](meshes/p3dx/chassis.stl)、[车轮和后万向轮装配](xacro/p3dx/pioneer3dx_body.xacro)及[整车模型](xacro/p3dx/pioneer3dx.xacro)。

| 用途 | 车型 | 入口 |
| --- | --- | --- |
| 原版模型独立演示 | Pioneer 3-DX 三轮车 | [独立 Gazebo 启动文件](launch/gazebo.launch) |
| 现有训练、TEB 与混合导航 | 四轮车 | [四轮模型](../../src/my_robot_gazebo/urdf/my_robot.urdf.xacro) · [运行指南](../../docs/guide-zh.md) |

## 单独启动

在装有 ROS Noetic、Xacro、Gazebo Classic、`gazebo_ros`、`gazebo_plugins` 和 `robot_state_publisher` 的环境中，从仓库根目录执行以下命令。括号内使用独立的 ROS 和 Gazebo 端口，退出后不会改变当前终端的设置。

```bash
(
  source /opt/ros/noetic/setup.bash
  export ROS_PACKAGE_PATH="$PWD/models:$ROS_PACKAGE_PATH"
  export ROS_MASTER_URI=http://127.0.0.1:11321
  export GAZEBO_MASTER_URI=http://127.0.0.1:11355
  roslaunch -p 11321 td3_pioneer3dx gazebo.launch
)
```

演示只在空场景中加载 `p3dx`。控制和里程计话题为 `/p3dx/cmd_vel` 和 `/p3dx/odom`。按 Ctrl+C 退出。无需界面时在启动命令末尾加 `gui:=false`。

默认显示 VLP-16 模型。要生成 `/velodyne_points` 点云，请先安装与 Noetic 匹配的 `velodyne_gazebo_plugins`，再给上述启动命令加 `velodyne_plugin:=true`。原版点云和现有四轮车的二维激光输入不同，演示不会加载训练权重或启动导航。

## Model notes

Run the block above from the repository root for a standalone Gazebo demo. The package lives outside `src/`. No changes to catkin's default source tree or the four-wheel launch files are needed. The demo keeps the VLP-16 geometry visible and enables point clouds only when requested. The Xacro itself defaults to the original sensor configuration.

To inspect the URDF without starting Gazebo, run the following in a Noetic shell at the repository root.

```bash
xacro models/td3_pioneer3dx/xacro/p3dx/pioneer3dx.xacro > /tmp/td3_pioneer3dx.urdf
```

The package retains the original chassis, wheel and sensor geometry. It resolves mesh URLs locally, puts the drive and joint state plugins under `/p3dx`, uses one joint state publisher and binds the depth camera frame to its link. The STL headers omit the Blender export path. Three VLP-16 Collada node names were normalized for XML compatibility without changing their vertices. The [source and license notes](../../THIRD_PARTY.md) cover both the Pioneer and VLP-16 assets.
