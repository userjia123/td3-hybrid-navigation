# Training TD3 to guide TEB

This guide applies to `feature/td3-guided-teb`. The training loop collects real Gazebo trajectories with move_base, TEB and the same [supervisor](../src/nav_global_planner/src/teb_guidance/learned.py) used for inference. A separate Python process updates the actor and twin critics between episodes. This keeps training computation out of the navigation callbacks.

## 1. Prepare a local machine or cloud instance

Use a Linux host with an x86-64 ROS Noetic installation, Gazebo Classic, AMCL, move_base, the TEB plugin and Python with NumPy, PyTorch and TensorBoard. A working ROS installation and the simulator are required even if the host has a GPU. No desktop, RViz, physical robot or pre-trained weights are required.

```bash
git clone --branch feature/td3-guided-teb https://github.com/userjia123/td3-hybrid-navigation.git
cd td3-hybrid-navigation
```

For the Ubuntu 20.04 bootstrap, follow the [build instructions](../README.md#build-a-fresh-checkout). On a provisioned machine use the commands below. If you built TEB in a separate workspace, set `TEB_SETUP` to the absolute path of its `devel/setup.bash` before sourcing the environment. Use the same shell for the commands in this guide.

```bash
./scripts/build_workspace.sh -j2
source scripts/setup_env.sh
rospack find teb_local_planner
./scripts/smoke_test.sh
python3 -c 'import torch; print(torch.__version__, torch.cuda.is_available())'
```

The supplied environment pins a CPU build of PyTorch. With a compatible CUDA build, `--device auto` selects CUDA when PyTorch detects it. `--device cuda` exits if CUDA is unavailable. The simulator, navigation stack and NumPy policy still use the CPU. The trainer runs one simulator at a time, so measure episode throughput on your host before paying for a long run.

## 2. Check training and resume

The following short run intentionally uses a small replay batch. It checks the data flow, gradient steps, export and resume. Give every new run an empty directory.

```bash
RUN="$PWD/guide_runs/smoke"
./scripts/train_td3_teb.sh --run-dir "$RUN" --device cpu \
  --episodes 1 --batch-size 8 --warmup 8 --eval-every 0 --keep-trials
./scripts/train_td3_teb.sh --run-dir "$RUN" --device cpu \
  --resume --episodes 2 --eval-every 0 --keep-trials
./scripts/train_td3_teb.sh --eval-only "$RUN/actor.npz" \
  --run-dir "$PWD/guide_runs/smoke-eval" --keep-trials
```

Check `metrics.jsonl` for growing `total_samples`, `critic_updates` and `actor_updates`. The second rollout should use the previous episode's `exported_sha256` as its `actor_sha256`. In evaluation the actor stays fixed and exploration noise is zero. The three checks include opposite approaches that stop at the center and a faster continuous crossing. A clean crossing may use no via points.

**Read the decision counters before attributing success to TD3.** `policy_starts` counts accepted detour requests. `wait_limit_starts` counts detours started by the 1.6 s cap while the actor still requested a wait. `motion_blocks` counts requests suppressed by the motion guard. These describe timing. The `guided` and `fallbacks` counters describe geometry, including refinements for an ongoing detour. A run can use learned geometry after the wait cap intervenes.

The [reference smoke run](../experiments/td3-teb/smoke.csv) used CPU PyTorch 1.13.1 on Ubuntu 22.04 under WSL 2 with Noetic, AMCL and Gazebo Classic. After the two episodes above it resumed once more with `--episodes 3 --eval-every 3`. The first three rows are the periodic evaluation. The fourth is a separate test with the reloaded `best.npz` and a cylinder stopping in the center after entering at 0.18 m/s. All 99 recorded actions matched the exported NumPy policy on their logged observations. The repository contains the metrics only. Train a new policy for experiments.

## 3. Start a longer run

Use a persistent directory on the server. The values below are starting settings, with no convergence guarantee. Leave the small smoke-test buffer settings behind by choosing a new directory.

```bash
RUN="$HOME/td3-runs/aisle-v1"
./scripts/train_td3_teb.sh --run-dir "$RUN" --episodes 500 --eval-every 25 --device auto
```

To resume after interruption, run the following from the same checkout with the ROS environment loaded. The episode count is the total target. To extend a finished 500-episode run, increase it. The training configuration is read from `config.json`. Keep it with `latest.npz` when moving to another host.

```bash
RUN="$HOME/td3-runs/aisle-v1"
./scripts/train_td3_teb.sh --run-dir "$RUN" --resume --episodes 500 --eval-every 25 --device auto
```

Use a second terminal for TensorBoard. For remote access forward port 6006 over SSH to your own machine.

```bash
tensorboard --logdir "$HOME/td3-runs/aisle-v1/events" --host 127.0.0.1 --port 6006
```

| File | Contents |
| --- | --- |
| `config.json` | Seed, exploration schedule, warmup, batch size and update ratio |
| `latest.npz` | Full episode checkpoint with online and target networks, optimizers, replay memory, counters, random generator states and best validation score |
| `actor.npz` | Current inference model with a versioned schema, exported even during warmup |
| `best.npz` | Best periodic evaluation, available after a successful evaluation cycle |
| `metrics.jsonl`, `events/` | Episode statistics, losses and validation metrics |
| `train-*/trial/`, `eval*-*/trial/` | Raw traces and logs when `--keep-trials` is enabled |

By default the trainer discards raw per-trial files after scoring. Save them when debugging. It writes checkpoints atomically after each training episode. An interrupted episode restarts from the last checkpoint. Simulation timing and AMCL estimates can vary across runs.

## 4. Evaluate or deploy

Use an exported actor on a machine with the built workspace. The older `TD3_lidar_actor.pth` directly outputs velocities. The guide expects `actor.npz` or `best.npz`. Keep the full checkpoint for resuming training.

```bash
MODEL="$HOME/td3-runs/aisle-v1/best.npz"
./scripts/run_navigation.sh td3-teb amcl "$MODEL"
```

Close that session before running the isolated tests. For the second command, use an output directory that does not already exist.

```bash
python3 scripts/dynamic_crossing.py td3-teb /tmp/guide-stop \
  --guide-model "$MODEL" --long --scenario stop --timeout 45
bash scripts/benchmark_rule_teb.sh /tmp/all-planners "$MODEL"
```

With a model the batch compares original TEB, clearance-only TEB, rule guidance and TD3 guidance over six matched obstacle conditions, plus two unobstructed checks. Without a model it runs the [original 19-trial comparison](../experiments/rule-teb/README.md). The [analysis script](../scripts/compare_rule_teb.py) checks the actor hash, first-plan tracking, continuous return, command gate and cylinder contacts. The fixed evaluation cases select checkpoints. Use additional unseen speeds, positions, obstacle shapes and maps before making performance claims.

## What the agent learns

**Observations.** An observation contains 20 robot-relative scan sectors clipped at 4 m and divided by 4, followed by 12 normalized path and obstacle features. These encode cross-track and heading errors, distance to the conflict, its two lateral edges, estimated transverse speed, current planner side preference, stability, stationary waiting time, locked side, offset and return distance. The scan history is transformed at sensor timestamps. Neither the scenario label nor Gazebo object poses enter the actor.

**Actions.** The actor proposes three values in [−1, 1] approximately every 0.4 s during a conflict. A negative first value requests more waiting. A nonnegative value requests a detour. The second chooses a side and a margin of 0.37 to 0.48 m beyond the detected edge. Near-neutral lateral values defer to the current plan when it has a side preference. The third maps to a return distance of 0.78 to 1.18 m beyond the estimated blockage. During a detour the selected side stays fixed and refinements are smoothed.

**Limits.** The supervisor stops before assessing motion. It requires a stable obstruction for a bypass, caps extra policy waiting at 1.6 s once stability is established and checks sampled path segments against scan points. It may reject an unsafe refinement, retain the previous guides or try the rule-based alternative. If neither flank is feasible the robot waits. TEB checks its own local trajectory. Sensors that go stale close the command gate. These constraints are part of the simulated controller. Hardware safety, occluded obstacles, crowds and arbitrary warehouse geometries remain unverified.

**Learning.** The [trainer](../src/TD3/train_teb.py) varies crossing direction, speed, longitudinal crossing position and stopping position. Two of three training episodes contain a persistent obstruction. The [reward](../src/TD3/guide_rollout.py) uses executed motion, time, geometric proximity to the cylinder, command changes, intervention penalties and post-pass tracking. It penalizes cylinder contact and timeout, and rewards reaching the goal and holding the first route. Simulator poses are available to scoring only. A cylinder bumper cannot detect every type of collision.

The [learner](../src/TD3/guide_td3.py) stores requested actions and observed outcomes in a 100,000-transition ring buffer. It uses clipped target noise, the lower of the twin target Q estimates, a discount of 0.98, an actor update every two critic updates and a target interpolation factor of 0.005. Default optimization starts after 128 decisions with batches of 64. Periodic evaluation ranks by goals, fewer cylinder contacts, early guided bypasses and then average return. Inspect `guide_actions.json` for the distinction between policy outputs, guard interventions and accepted anchors. Compare `via_points.json`, `teb_cmd.json` and `commands.json` for actual control behavior.
