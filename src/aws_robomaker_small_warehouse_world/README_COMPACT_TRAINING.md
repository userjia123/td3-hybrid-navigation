# Compact TD3 training world

`worlds/compact_training_warehouse.world` is the default TD3 training map in
this workspace. It is an 8.8 m square, low-poly derivative layout added for
fast early-stage training. The original AWS Small Warehouse worlds remain in
`worlds/` for later validation.

The package was obtained from the `ros1` branch of
https://github.com/aws-robotics/aws-robomaker-small-warehouse-world and retains
its original `LICENSE` file.

The compact map uses nine safe aisle waypoints defined in
`src/TD3/lidar_env.py`. Set `TD3_TRAINING_LAYOUT=range` to restore continuous
rectangular sampling for another map.
