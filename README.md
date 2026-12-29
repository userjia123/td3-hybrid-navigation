# TD3-Guided TEB Navigation

**Should the robot wait for a crossing obstacle or steer around it?** On this branch TD3 proposes a wait or bypass, a signed lateral offset and a return distance. TEB optimizes the local trajectory and computes velocity commands. The supervisor checks the scan, gates those commands and measures the return to the original global route. The older direct-velocity TD3 controller remains available separately.

[Train the guide](docs/td3-teb.md) · [Guide policy](src/nav_global_planner/src/teb_guidance/learned.py) · [Run in Gazebo](#run-in-gazebo) · [Historical data](experiments/legacy/README.md) · [Chinese guide](docs/guide-zh.md)

**Rule-guided TEB** adds a separate, training-free navigation mode. It waits for a moving obstacle, guides TEB around a persistent blockage and returns to the original route. See the [19-trial Gazebo comparison](experiments/rule-teb/README.md) for results and reproduction steps.

![ROS Noetic](https://img.shields.io/badge/ROS-Noetic-22314e)
![Gazebo Classic](https://img.shields.io/badge/Gazebo-Classic-e87524)
[![License MIT](https://img.shields.io/badge/license-MIT-237c55)](LICENSE)

## How TD3 guides TEB

```mermaid
flowchart TD
    P[Freeze the first global path] --> F[Follow with TEB]
    F -->|Blocked| Y[Stop and track LiDAR clusters]
    Y -->|Corridor clear for 0.4 s| F
    Y -->|Motion estimate ready| A[TD3 proposes timing, offset and return distance]
    A -->|Still moving or waiting| Y
    A -->|Stable obstruction| C[Check the proposed detour against LiDAR]
    C -->|No feasible side| Y
    C -->|Feasible points in odom| B[TEB optimizes a bypass]
    B -->|Past obstruction| R[Guide back to the first plan]
    R -->|Aligned for 0.5 s| F
```

The [supervisor](src/nav_global_planner/scripts/rule_teb.py) evaluates the guide about every 0.4 s during a conflict. It can reject an unsafe proposal, use a checked rule-based alternative or hold position. During a bypass the selected side stays fixed while TD3 refines the anchors. The ROS node uses a NumPy export. Only training needs PyTorch.

After [building the workspace](#build-a-fresh-checkout), try two short CPU episodes and load the resulting model into a separate headless Gazebo trial.

```bash
source scripts/setup_env.sh
./scripts/train_td3_teb.sh --run-dir guide_runs/smoke --device cpu \
  --episodes 2 --warmup 8 --batch-size 8 --eval-every 0 --keep-trials
python3 scripts/dynamic_crossing.py td3-teb /tmp/td3-teb-stop \
  --long --scenario stop --timeout 45 --guide-model guide_runs/smoke/actor.npz
```

This is an integration check. Two episodes cannot establish policy quality. For a longer run, use a fresh directory and the [training, checkpoint and evaluation guide](docs/td3-teb.md). The guide model has 32 inputs and 3 outputs. The older 24-input velocity Actor is incompatible.

### Local verification

A three-episode CPU run collected 66 decisions across two restarts and completed 66 twin-critic updates and 33 actor updates. The [evaluation and reload log](experiments/td3-teb/smoke.csv) covers four zero-noise Gazebo runs with the same exported actor. All four reached the goal with no recorded cylinder contact. In the three blocked-aisle runs the **1.6 s waiting limit triggered each bypass**. TD3 supplied the guide geometry and TEB computed the velocities. The short run verifies the pipeline, including intervention reporting. Learning when to initiate a detour remains a training objective.

## Original TD3 velocity controller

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

The [standalone launch file](src/nav_global_planner/launch/drl_navigator_standalone.launch) configures `global_planner` for A* search with grid-based path extraction. The controller locates the nearest point on a new plan, then updates progress from the robot pose within a forward search window. The obstacle check starts at that index. A separate steering target lies 0.50 m farther along the path. In the robot frame, let the selected point be $(x,y)$ and let $d_g$ be the distance to the final goal.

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

## How the original velocity policy learns the detour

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
git clone --branch feature/td3-guided-teb https://github.com/userjia123/td3-hybrid-navigation.git
cd td3-hybrid-navigation
CARTOGRAPHER_MODE=none ./scripts/bootstrap_ubuntu20_noetic.sh
source scripts/setup_env.sh
./scripts/smoke_test.sh
```

With dependencies already installed, replace the bootstrap command with `./scripts/build_workspace.sh -j3`. The smoke test checks Python imports, shell syntax and ROS launch descriptions. It does not drive the robot.

### Train and load the original velocity Actor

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
| Rule-guided TEB with no Actor | `./scripts/run_navigation.sh rule amcl` |
| TD3-guided TEB with a guide export | `./scripts/run_navigation.sh td3-teb amcl guide_runs/smoke/actor.npz` |
| Headless hybrid session | `NAV_GUI=false ./scripts/run_navigation.sh drl amcl` |

Close each session before switching modes. For online mapping, install `cartographer_ros` and substitute `cartographer` for `amcl`. The [ROS 2 notes](ros2_migration/ROS2_MIGRATION.md) describe a future port.

In headless mode, send the same example goal from a second terminal connected to the simulation's ROS master.

```bash
source scripts/setup_env.sh
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 1.2, y: 0.0}, orientation: {w: 1.0}}}'
```

### Test a moving obstacle in Gazebo

Build the workspace after changing the C++ controller. The [crossing test](scripts/dynamic_crossing.py) starts a fresh Gazebo and ROS master for each run. It spawns a [cylinder](scripts/crossing.sdf) with collision geometry and a contact sensor. The vehicle starts at the origin and heads toward (3.60, 0) m. After the first plan, the cylinder moves at 0.14 m/s from y = −0.90 to +0.90 m at x = 2.45 m. Only the obstacle receives scripted poses. The navigation stack drives the robot using simulated sensors.

Use a new output directory per trial. Both hybrid modes require a matching 2D LiDAR Actor. TEB requires the `teb_local_planner` plugin. Add `--gui` to see Gazebo and RViz, or `--speed 0` to keep the cylinder outside the aisle.

```bash
source scripts/setup_env.sh
python3 scripts/dynamic_crossing.py drl /tmp/hybrid-01
python3 scripts/dynamic_crossing.py guarded /tmp/guarded-01
python3 scripts/dynamic_crossing.py teb /tmp/teb-01
```

The default `drl` mode keeps TD3 in control until the robot approaches its rejoin target. The optional `guarded` experiment adds a recovery state. If the target bearing exceeds 1 rad in magnitude, the robot stops. Two distinct costmap updates must show an unobstructed path ahead and a low-cost connection to the steering target before geometric tracking resumes. A persistent blockage can leave the vehicle waiting. This mode also stops if no rejoin point is found after a confirmed blockage. Report guarded recovery separately from a policy reaching its target unaided.

Inspect `summary.json` for the state transitions and cylinder contacts. Compare `actions.json` (Actor predictions only) with `commands.json` (observed velocity commands). The match count uses a 50 ms window. `trace.csv` records Gazebo world poses, map-frame localization and distance to the **first** global plan in `plan.json`. The first sample with world x ≥ 2.85 m and map-frame path error ≤ 0.10 m counts as returning to the route after passing. Goal completion uses each stack's own tolerances. A 30 s timeout, cylinder contact or terminal navigation status ends the trial.

### Let a crossing obstacle pass or guide TEB around it

Rebuild with `./scripts/build_workspace.sh -j2` and source `scripts/setup_env.sh`.
The optional [supervisor](src/nav_global_planner/src/teb_guidance/__init__.py)
freezes the first map-frame plan for each goal. It uses timestamped LiDAR scans
and TF to measure lateral motion in the path frame. It has no access to the
obstacle script, Gazebo poses or the scenario label.

1. **Follow and yield.** The [ROS node](src/nav_global_planner/scripts/rule_teb.py)
   forwards TEB commands until a cluster occupies the upcoming corridor.
   It publishes zero velocity while observing the obstacle. A clear corridor
   for 0.4 s releases the stop. Stale scans, missing TF and stale commands
   close the command gate.
2. **Bypass.** At least 1.2 s of fresh, spatially stable returns and a fitted
   transverse speed below 0.045 m/s trigger a check of both flanks. The node
   chooses a scan-clear set of anchors, favoring the current global detour.
   It transforms them to the local costmap frame (`odom`) and sends them to
   `/move_base/TebLocalPlannerROS/via_points`. TEB computes the commands and
   still checks feasibility. If no flank is available the robot stays stopped.
3. **Rejoin.** Past the obstruction, guide points converge on the first plan.
   Once the path ahead is clear and lateral and heading errors stay within
   0.10 m and 15 degrees for 0.5 s, the node removes the guidance.

For the longer course, the robot starts at x = −2.45 m, the obstacle crosses
at x = 0 and the goal remains at x = 3.60 m. The logger scores each controller
against its own first plan, including when move_base replans. Run a single
test or the complete comparison in a new directory.

```bash
python3 scripts/dynamic_crossing.py rule /tmp/guided-01 --long --scenario stop --timeout 45
bash scripts/benchmark_rule_teb.sh /tmp/teb-comparison
```

The batch includes original TEB, the same planner with only
`min_obstacle_dist` increased from 0.008 to 0.05 m, and guided TEB with that
same clearance. Each runs a crossing and a mid-aisle stop from both directions
at 0.14 m/s, then from negative y at 0.18 m/s. An extra unobstructed run
checks for false yielding. `decisions.json`, `via_points.json`, `teb_cmd.json`
and `commands.json` distinguish decisions, guide points, proposals and applied
commands. Recompute `comparison.csv` with
`python3 scripts/compare_rule_teb.py /tmp/teb-comparison`.

The straight-aisle check starts 0.40 m past the obstacle. It requires 0.5 s
of continuous heading and position agreement. An early return additionally
requires at least 1 m left at confirmation and another uninterrupted metre
of progress in bounds. A vehicle that yielded on the line can meet this
criterion without ever detouring. The `world_*` columns repeat the check
with Gazebo poses against the same first route, using the compact map's
known alignment with the simulator. Only the cylinder has a contact sensor.
The geometric gap estimate uses the configured unpadded footprint.
This single-obstacle experiment assumes a valid reference and a visible
obstacle. It does not certify behavior in crowds or on physical hardware.

## Data and limitations

**What was tested.** On Ubuntu 22.04 under WSL 2 with ROS Noetic, Gazebo Classic 11.10.2, Python 3.10 and PyTorch 1.13.1 CPU, the workspace built and completed a short training run. The hybrid node loaded the resulting Actor, and the robot reached the straight-aisle goal within the configured position tolerance. This used an existing Noetic installation. The Ubuntu 20.04 bootstrap is a separate setup path.

A separate ROS test supplied synthetic costmap, scan and pose messages to the compiled controller and the Python policy service. It exercised tracking, TD3 handover, rejoining, heading correction and stopping. Successful transitions alone do not establish that a learned policy can clear a moving obstacle.

- Current training writes TensorBoard events to `src/TD3/runs/`, evaluation rewards to `src/TD3/results/TD3_lidar.npy` and checkpoints to `src/TD3/pytorch_models/`. Run `tensorboard --logdir src/TD3/runs` to inspect new runs.
- The [historical CSV](experiments/legacy/scalars.csv) contains 1,315 scalar observations from 20 runs. The [legacy checkpoints](experiments/legacy/README.md) use an earlier observation convention. Train a matching 2D LiDAR Actor before running hybrid mode.
- In default mode, tracking can continue if no suitable rejoin point is found. A collision flag can trigger reverse motion at 0.05 m/s without a separate rear clearance check. The cylinder sensor only reports contacts with that model. **Use this implementation in simulation.**
- The comparison preserves the two stacks' own parameters. TEB runs under move_base with repeated global planning, while the hybrid controller retains its initial path. Goal tolerances and angular speed limits also differ. The short training run tests integration and cannot establish which algorithm performs better after training.

## Contributing and license

For reproducible issues or pull requests, include the launch mode, map, start and goal poses, random seed and checkpoint identifier. Run `./scripts/smoke_test.sh` after changing launch files.

Original code is available under [MIT](LICENSE). See [third-party notices](THIRD_PARTY.md) for the upstream TD3 implementation, AWS world, robot models and optional ROS packages.
