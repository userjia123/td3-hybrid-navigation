# TD3 Hybrid Navigation

**How can a robot detour around a new obstacle without losing the route it was following?** This ROS Noetic workspace uses the global path twice. It guides normal driving and supplies a temporary goal beyond a blockage. A TD3 policy steers toward that goal using 2D LiDAR and odometry. The geometric tracker resumes from the selected path index once the robot gets close enough.

[Controller](src/drl_navigator/src/navigation_controller.cpp) · [TD3 training](src/TD3/train_td3.py) · [Run in Gazebo](#run-in-gazebo) · [Historical data](experiments/legacy/README.md) · [Chinese guide](docs/guide-zh.md)

![ROS Noetic](https://img.shields.io/badge/ROS-Noetic-22314e)
![Gazebo Classic](https://img.shields.io/badge/Gazebo-Classic-e87524)
[![License MIT](https://img.shields.io/badge/license-MIT-237c55)](LICENSE)

## How the two controllers work together

Imagine a box appears in an aisle after the global planner has generated a route. The path tracker can still see the intended route beyond the box. The controller searches that part of the path for a low-cost point and gives TD3 a concrete local objective. The policy decides how to steer around the box. The global path determines where the detour should end.

**The fusion happens through a state machine.** Only one controller supplies velocity at a time. The [TEB baseline](src/nav_global_planner/launch/drl_navigator_movebase.launch) runs in a separate `move_base` session for comparison.

```mermaid
flowchart TD
    A[Global path and costmap available] --> B[Track the path by curvature]
    B -->|Blocked for three cycles| C{Rejoin point found?}
    C -->|No| B
    C -->|Yes| D[TD3 steers toward the rejoin point]
    D -->|Within 0.30 m| B
    B -->|Within 0.30 m of final goal| E[Rotate to the final path heading]
    E -->|Yaw error at most 0.10 rad| F[Stop]
```

### 1. Follow the global path

The [standalone launch file](src/nav_global_planner/launch/drl_navigator_standalone.launch) configures `global_planner` for A* search with grid-based path extraction. The controller receives the path and its occupancy grid, then looks 0.50 m along the path from the active index. In the robot frame, let the selected point be $(x,y)$ and let $d_g$ be the distance to the final goal.

When the point is ahead and the absolute bearing error is at most 1 rad, the controller uses a pure-pursuit curvature and slows down for tight turns and the approach to the goal.

$$
\begin{aligned}
\kappa &= \frac{2y}{\max(0.01,x^2+y^2)} \\
v &= \operatorname{clip}\left(\min\left(\frac{0.40}{1+1.5|\kappa|},\,0.30d_g\right),0.05,0.40\right) \\
\omega &= \operatorname{clip}(v\kappa,-0.60,0.60)
\end{aligned}
$$

For a point behind the robot or a larger bearing error, it turns in place first. Near the final goal, it stops translating and corrects the remaining yaw error.

### 2. Decide when to hand over

The [C++ controller](src/drl_navigator/src/navigation_controller.cpp) runs at 10 Hz. These are the defaults used by the standalone launch.

| Decision | Rule | Purpose |
| --- | --- | --- |
| Detect a blockage | Inspect up to 1.20 m of path from the active index. A grid value ≥ 70, an unknown cell or an out-of-map point counts as blocked. | Focus on obstacles along the planned route. |
| Confirm persistence | Require three consecutive blocked control cycles. A clear check resets the counter. | Filter isolated detections. The cycles can share a costmap update. |
| Select a rejoin point | After the blockage, add the distance from the previous point whenever the current cost is ≤ 25. Reset on a higher-cost or invalid cell. Select the first point reaching 0.40 m. | Give the policy a target on a low-cost stretch of the original path. |
| Return to tracking | Transform the selected point into `base_footprint` each cycle. Within 0.30 m, resume tracking from its index. | Keep the detour local. |
| Finish | Within 0.30 m of the final pose, rotate until the absolute heading error is ≤ 0.10 rad. | Treat position and heading separately. |

The 0.40 m criterion measures distance **along the path**. It does not guarantee 0.40 m of physical clearance around the robot.

### 3. Steer with a learned policy

The controller sends the rejoin point to [`DRLforSpeed`](src/drl_navigator/scripts/move_srv.py). The [runtime encoder](src/drl_navigator/scripts/car_srvenv.py) builds a 24-element observation using the same layout as the [training environment](src/TD3/lidar_env.py).

| Inputs | Encoding |
| --- | --- |
| 20 laser readings | Divide a full scan into 20 sectors. Take the minimum range in each sector, cap it at 10 m and divide by 10. |
| 2 goal features | Distance to the local target divided by 10 m and signed bearing divided by $\pi$. |
| 2 motion features | Measured forward speed divided by 0.40 m/s and yaw rate divided by 0.60 rad/s. |

The Actor has layers of size **24 → 800 → 600 → 2**. ReLU activates the hidden layers. The two `tanh` outputs $(a_v,a_\omega)$ become forward speed $v=0.20(a_v+1)$ m/s and yaw rate $\omega=0.60a_\omega$ rad/s. Only the Actor is needed during navigation.

## How TD3 learns the detour

Training samples a start and a goal near nine aisle points in the [compact warehouse](src/aws_robomaker_small_warehouse_world/worlds/compact_training_warehouse.world). During deployment the controller substitutes a rejoin point for the training goal. This shared goal representation connects navigation to training.

The [trainer](src/TD3/train_td3.py) samples transitions from a replay buffer. For a transition $(s,a,r,s',d)$, the target Actor proposes a noisy next action and the two target critics estimate its value.

$$
\begin{aligned}
a' &= \operatorname{clip}\left(\pi_{\mathrm{targ}}(s')+\operatorname{clip}(\epsilon,-0.5,0.5),-1,1\right) \\
y &= r + 0.99(1-d)\min_{i\in\{1,2\}}Q_{i,\mathrm{targ}}(s',a')
\end{aligned}
$$

- **Twin critics** each minimize squared error against $y$. Using the smaller estimate limits optimistic value targets.
- **Target policy smoothing** uses Gaussian noise with standard deviation 0.20 before clipping. This trains the critics on nearby actions.
- **Delayed updates** optimize the Actor against the first critic every other gradient iteration within a training call. The target networks then move 0.5% toward the updated networks.

**Reward.** Reaching the goal earns +100. A laser return below 0.25 m incurs −100 if the goal has not been reached. For a nonterminal step, let $d_t$ be goal distance, $m_t$ the closest laser return in metres and $u_t$ the normalized action sent to the environment.

$$
r_t=5(d_{t-1}-0.99d_t)-2\max(0,0.5-m_t)
-0.05\lVert u_t-u_{t-1}\rVert^2-0.02|u_{t,\omega}|-0.01
$$

The first term rewards progress. The remaining terms penalize proximity to obstacles, abrupt action changes, turning and elapsed steps.

## Run in Gazebo

The default [four-wheel robot](src/my_robot_gazebo/urdf/my_robot.urdf.xacro) is used for training, hybrid navigation and the TEB baseline. The original [Pioneer 3-DX](models/td3_pioneer3dx) has its own standalone demo outside the catkin workspace.

### Build a fresh checkout

The [bootstrap script](scripts/bootstrap_ubuntu20_noetic.sh) targets Ubuntu 20.04 x86-64, ROS Noetic, Gazebo Classic and Python 3.8. It uses sudo to install packages, configures rosdep, creates or updates the `ros_drl` Conda environment and builds with catkin.

```bash
git clone https://github.com/userjia123/td3-hybrid-navigation.git
cd td3-hybrid-navigation
CARTOGRAPHER_MODE=none ./scripts/bootstrap_ubuntu20_noetic.sh
source scripts/setup_env.sh
./scripts/smoke_test.sh
```

With dependencies already installed, replace the bootstrap command with `./scripts/build_workspace.sh -j3`. The smoke test checks Python imports, shell syntax and ROS launch descriptions. It does not drive the robot.

### Train and load an Actor

Use a fresh checkout for this short pipeline test. It writes to the same deployment path as a full run and **can replace an existing Actor**.

```bash
TD3_MAX_TIMESTEPS=36 TD3_MAX_EPISODE_STEPS=12 TD3_EVAL_EPISODES=1 \
  ./scripts/train_td3.sh
cmp src/TD3/pytorch_models/TD3_lidar_actor.pth \
    src/drl_navigator/scripts/models/TD3_lidar_actor.pth
./scripts/run_navigation.sh drl amcl
```

For a full run, use `./scripts/train_td3.sh` without overrides. Defaults are one million environment steps, up to 500 steps per episode and ten evaluation episodes. Evaluation starts at an episode boundary after each 5,000-step interval and again at normal completion. The short run exercises the data flow and produces an unvalidated policy.

### Send a navigation goal

The robot starts near the center of an 8.8 m square warehouse. In RViz, check the laser scan against the map. Use **2D Nav Goal** to select a free point in the central aisle, such as `(1.2, 0)`, with the arrow pointing along positive x. A clear aisle tests the geometric tracker. To observe a handover, the active path must become blocked while a low-cost section remains reachable farther along it.

| Experiment | Command |
| --- | --- |
| Hybrid with a trained Actor | `./scripts/run_navigation.sh drl amcl` |
| TEB baseline with `teb_local_planner` installed | `./scripts/run_navigation.sh teb amcl` |
| Headless hybrid session | `NAV_GUI=false ./scripts/run_navigation.sh drl amcl` |

Close each session before switching modes. For online mapping, install `cartographer_ros` and substitute `cartographer` for `amcl`. The [ROS 2 notes](ros2_migration/ROS2_MIGRATION.md) describe a future port.

In headless mode, send the same example goal from a second terminal connected to the simulation's ROS master.

```bash
source scripts/setup_env.sh
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 1.2, y: 0.0}, orientation: {w: 1.0}}}'
```

## Data and limitations

**What was tested.** On Ubuntu 22.04 under WSL 2 with ROS Noetic, Gazebo Classic 11.10.2, Python 3.10 and PyTorch 1.13.1 CPU, the workspace built and completed a short training run. The hybrid node loaded the resulting Actor, and the robot reached the straight-aisle goal within the configured position tolerance. This used an existing Noetic installation. The Ubuntu 20.04 bootstrap is a separate setup path.

A separate ROS test supplied synthetic costmap, scan and pose messages to the compiled controller and the Python policy service. It exercised tracking, TD3 handover, rejoining, heading correction and stopping. Successful transitions alone do not establish that a learned policy can clear a moving obstacle.

- Current training writes TensorBoard events to `src/TD3/runs/`, evaluation rewards to `src/TD3/results/TD3_lidar.npy` and checkpoints to `src/TD3/pytorch_models/`. Run `tensorboard --logdir src/TD3/runs` to inspect new runs.
- The [historical CSV](experiments/legacy/scalars.csv) contains 1,315 scalar observations from 20 runs. The [legacy checkpoints](experiments/legacy/README.md) use an earlier observation convention. Train a matching 2D LiDAR Actor before running hybrid mode.
- The tracking index advances by a lookahead step on each tracking cycle and can move ahead of the robot. If the search finds no suitable rejoin point, tracking can continue. A collision flag can trigger reverse motion at 0.05 m/s without a separate rear clearance check. **Use this implementation in simulation.**
- A matched TEB and TD3 comparison requires identical maps, start and goal poses, localization settings and obstacle timing. The archive does not contain such a benchmark.

## Contributing and license

For reproducible issues or pull requests, include the launch mode, map, start and goal poses, random seed and checkpoint identifier. Run `./scripts/smoke_test.sh` after changing launch files.

Original code is available under [MIT](LICENSE). See [third-party notices](THIRD_PARTY.md) for the upstream TD3 implementation, AWS world, robot models and optional ROS packages.
