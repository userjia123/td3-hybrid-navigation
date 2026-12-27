# TD3 Hybrid Navigation

[中文使用指南与融合方法](docs/guide-zh.md) · [Controller](src/drl_navigator/src/navigation_controller.cpp) · [Training](src/TD3/train_td3.py) · [Historical data](experiments/legacy/README.md)

![ROS Noetic](https://img.shields.io/badge/ROS-Noetic-22314e)
![Gazebo Classic](https://img.shields.io/badge/Gazebo-Classic-e87524)
[![License MIT](https://img.shields.io/badge/license-MIT-237c55)](LICENSE)

A four-wheel mobile robot follows a global path in Gazebo. When an obstacle persists on that path, a TD3 policy uses a 2D laser scan to steer toward a point beyond the obstruction. Once the robot rejoins the path, the geometric controller takes over again.

Training, TEB and hybrid navigation use the [four-wheel robot](src/my_robot_gazebo/urdf/my_robot.urdf.xacro). The original [Pioneer 3-DX](models/td3_pioneer3dx) has two drive wheels and a rear caster. It has its own Gazebo demo outside the default workspace.

**Try the TEB baseline first.** It runs without learned weights. The hybrid mode requires an Actor trained with this workspace's 2D LiDAR encoder. The [archived checkpoints](experiments/legacy/README.md) belong to older experiments.

## How the controller switches

```mermaid
flowchart LR
    A[Global path + costmap] --> B[Track a lookahead point]
    B --> C{Path blocked for 3 cycles?}
    C -->|No| B
    C -->|Yes| D{Rejoin point available?}
    D -->|No| B
    D -->|Yes| E[TD3 local avoidance]
    E -->|Within 0.30 m of rejoin point| B
    B -->|Within 0.30 m of final goal| F[Align yaw]
    F -->|Error at most 0.10 rad| G[Stop]
```

The [standalone controller](src/drl_navigator/src/navigation_controller.cpp) checks 1.2 m of the path from the active index. It looks for 0.4 m of low-cost path beyond the blockage. During avoidance, [the ROS service](src/drl_navigator/scripts/move_srv.py) takes a local target and returns linear and angular velocity. TEB runs separately in `move_base` for comparison.

| Mode | Planner and controller | Entry point |
| --- | --- | --- |
| Baseline | GlobalPlanner and TEB | [move_base launch](src/nav_global_planner/launch/drl_navigator_movebase.launch) |
| Hybrid | GlobalPlanner, curvature tracking and TD3 | [standalone launch](src/nav_global_planner/launch/drl_navigator_standalone.launch) |
| Training | Headless Gazebo, PyTorch and replay buffer | [training environment](src/TD3/lidar_env.py) |

## Run in simulation

Use Ubuntu 20.04 x86-64, ROS Noetic, Gazebo Classic and Python 3.8. The [bootstrap script](scripts/bootstrap_ubuntu20_noetic.sh) uses sudo to install system packages, sets up rosdep, creates or updates the `ros_drl` Conda environment and builds with catkin. Review it before running on an existing ROS machine.

```bash
git clone https://github.com/userjia123/td3-hybrid-navigation.git
cd td3-hybrid-navigation
CARTOGRAPHER_MODE=none ./scripts/bootstrap_ubuntu20_noetic.sh
source scripts/setup_env.sh
./scripts/smoke_test.sh
./scripts/run_navigation.sh teb amcl
```

The default scene is an [8.8 m warehouse](src/aws_robomaker_small_warehouse_world/worlds/compact_training_warehouse.world) with four racks. Its [occupancy map](src/nav_global_planner/maps/compact) comes from the collision geometry. In RViz, check the initial pose near the center and use **2D Nav Goal** to pick a free aisle, for example near `(3, 0)`. Close the session before changing modes.

## Train and evaluate

```bash
./scripts/train_td3.sh
# After training, start a separate navigation session
./scripts/run_navigation.sh drl amcl
```

Training defaults to one million environment steps. Evaluation runs for ten episodes at episode boundaries after each 5,000-step interval. The trainer writes checkpoints to `src/TD3/pytorch_models/`, evaluation rewards to `src/TD3/results/TD3_lidar.npy` and TensorBoard events to `src/TD3/runs/`. It copies the Actor to `src/drl_navigator/scripts/models/TD3_lidar_actor.pth` during evaluation and at normal completion.

- For a short pipeline check, use `TD3_MAX_TIMESTEPS=100 ./scripts/train_td3.sh` in a fresh clone. It can overwrite the deployed Actor. A short run does not establish navigation quality.
- To inspect new runs, use `tensorboard --logdir src/TD3/runs`. The [historical CSV](experiments/legacy/scalars.csv) contains 1,315 scalar observations from 20 runs with data.
- For online mapping, install `cartographer_ros` and replace `amcl` with `cartographer`. The [ROS 2 notes](ros2_migration/ROS2_MIGRATION.md) describe a porting plan.
- To regenerate the AMCL map after editing the compact layout, run `python3 scripts/build_compact_map.py`.

## Scope and limitations

This is a simulation research workspace. The release configuration still needs a full Noetic/Gazebo run. The controller can continue tracking when it cannot select a rejoin point, and the collision branch can command reverse motion without a separate rear clearance test. Keep testing in simulation. The archive contains no matched TEB-versus-TD3 navigation benchmark.

## Contributing and license

For reproducible issues or pull requests, include the map, start and goal poses, launch mode, random seed and checkpoint identifier. Run `./scripts/smoke_test.sh` on Noetic after changing a launch file.

Original code is available under [MIT](LICENSE). See [credits and third-party notices](THIRD_PARTY.md) for the upstream TD3 implementation, AWS world, Cartographer configuration and optional ROS packages.
