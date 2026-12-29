# Yielding, bypassing and rejoining the original route

In this Gazebo batch the rule supervisor waited for all three moving cylinders to clear, bypassed all three cylinders that stopped in the aisle, and kept driving in the unobstructed trial. All 19 trials reached the goal without a recorded cylinder contact. Only the cylinder had a contact sensor.

The [per-trial CSV](comparison.csv) contains 18 comparisons and the extra clear-aisle check. The table shows medians over three conditions per row. Each condition ran once with each planner. These small samples describe this warehouse simulation.

| Obstacle | Planner | Time to goal | Maximum path error | Remaining at stable tracking | Early returns after bypass |
| --- | --- | ---: | ---: | ---: | ---: |
| Crosses | Original TEB | 40.03 s | 62.2 cm | 0.33 m | — |
| Crosses | Clearance only | 33.06 s | 146.1 cm | 0.68 m | — |
| Crosses | Rule-guided TEB | 24.09 s | 5.1 cm | 3.03 m | — |
| Stops | Original TEB | 27.67 s | 75.3 cm | 0.68 m | 1/3 |
| Stops | Clearance only | 20.96 s | 59.7 cm | 1.06 m | 2/3 |
| Stops | Rule-guided TEB | 22.61 s | 56.9 cm | 2.33 m | 3/3 |

For a persistent blockage, the clearance-only variant had the shortest median time to goal. Rule guidance restored tracking earlier. The guided robot stayed aligned through the rest of all three bypass runs.

## What the measurements mean

- **Setup.** Ubuntu 22.04 on WSL 2, ROS Noetic, Gazebo Classic, AMCL and the compact warehouse. The robot travels from (−2.45, 0) to (3.60, 0) m. A cylinder of radius 0.18 m crosses at x = 0 from y = −0.90 m to +0.90 m or stops at the center. Trial 1 uses 0.14 m/s, trial 2 reverses direction at 0.14 m/s, and trial 3 uses the original direction at 0.18 m/s. Timing starts with the first global plan. Each trial has a 45 s simulation limit.
- **Controls.** `teb` keeps the original 0.008 m minimum obstacle distance. `clearance` changes only this value to 0.05 m. `rule` uses 0.05 m, ordered via points with weight 28, and a velocity gate. All three use move_base and TEB. They require no TD3 weights.
- **Reference.** Each run is scored against its first global plan even when move_base replans. After the robot passes the obstacle by 0.40 m, stable tracking requires at least 0.50 s within 0.10 m of the path and 15° of the aisle heading. `remaining_m` measures the longitudinal distance to the goal at confirmation. `first_held_m` measures uninterrupted progress from there. Both must reach 1 m for `early_1m`. A robot that simply waited can pass this check without making a detour.
- **Cross-check.** The table uses AMCL poses. The `world_*` columns repeat the check with Gazebo poses in the aligned warehouse map. For a stopped cylinder, the median remaining distances were 1.07, 1.12 and 2.31 m respectively. A blank remaining distance means the stability condition was never met. Contact events and the geometric clearance estimate are separate measurements.

## Reproduce

Start with the [workspace setup](../../README.md#build-a-fresh-checkout) and an installed `teb_local_planner` plugin. From the repository root, choose a fresh output directory.

```bash
source scripts/setup_env.sh
python3 src/nav_global_planner/test/test_teb_guidance.py
bash scripts/benchmark_rule_teb.sh /tmp/teb-comparison
```

The [batch runner](../../scripts/benchmark_rule_teb.sh) launches one isolated simulator at a time. The [analysis script](../../scripts/compare_rule_teb.py) reads the resulting trajectories, first plans, commands and decisions and writes `comparison.csv`. To repeat the analysis on your own runs, use `python3 scripts/compare_rule_teb.py /tmp/teb-comparison`. This directory contains the reference summary only. Exact timings can vary with localization and simulation scheduling.
