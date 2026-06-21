# Sweepbot ROS 2 Humble Architecture

## Layering

Gazebo hardware simulation -> robot model -> differential drive control -> localization/SLAM -> global coverage planning + local tracking -> cleaning task state machine.

## Main Topics

- `/cmd_vel_raw`: local planner velocity command.
- `/cmd_vel`: smoothed command consumed by Gazebo diff-drive plugin.
- `/odom`: wheel odometry from Gazebo diff-drive plugin.
- `/imu/data`: simulated IMU.
- `/scan`: 2D lidar scan.
- `/map`: occupancy grid from SLAM Toolbox or static map server.
- `/global_path`: full coverage path or return-to-dock path.
- `/coverage_regions`: labeled raster cells from trapezoidal decomposition.
- `/cleaned_map`: free-space cells actually swept by the robot footprint.
- `/sweepbot/command`: task commands: `START_CLEANING`, `RETURN_DOCK`, `STOP`.
- `/sweepbot/coverage_progress`: swept cleanable-area ratio from 0.0 to 1.0.
- `/sweepbot/path_progress`: progress along the currently active global path.
- `/wheel_speeds`: constrained `[left, right]` wheel speeds in rad/s.
- `/sweepbot/task_state`: high-level state machine state.

## Run Flow

1. `sweepbot_full.launch.py` starts Gazebo, robot_state_publisher, localization, planner, controller, task manager, and RViz.
2. SLAM Toolbox publishes `/map` while Gazebo publishes `/odom`, `/scan`, and `/imu/data`.
3. The task manager waits for a map, then sends `START_CLEANING`.
4. The planner inflates obstacles, performs raster trapezoidal decomposition,
   and creates a clipped Z path along each region's long axis.
5. Region-centre A* lengths form the TSP cost matrix. Held-Karp DP (small jobs)
   or nearest-neighbor ordering (large jobs) selects the visit order; A* joins
   all region paths without diagonal corner cutting.
6. The DWA local planner samples acceleration-limited differential-drive arcs,
   enforces minimum moving turn radius, rejects laser collisions, and follows
   the global path.
7. The smoother applies final velocity, acceleration, and individual wheel
   speed limits before commands reach the diff-drive plugin.
8. The coverage monitor stamps the cleaning footprint into `/cleaned_map`.
   Once swept-area coverage reaches the configured threshold, the task manager
   sends `RETURN_DOCK` and uses path progress only for dock arrival.

## Extension Points

- Add forbidden-zone polygons before obstacle inflation.
- Replace the lightweight DWA node with Nav2 Controller Server if behavior trees, recovery servers, and layered costmaps are desired.
