# navigation_robot

ROS 2 Humble packages for mapping and autonomous navigation in Gazebo:

- **`robot_description_pkg`**: my own differential-drive AMR (URDF), a Gazebo house world, and **SLAM** with
  either **SLAM Toolbox** or **Cartographer**.
- **`navigation_pkg`**: **Nav2** navigation on a saved map, plus Cartographer mapping, using the TurtleBot3
  Burger in the TurtleBot3 world.

## The robot

`robot_description_pkg/urdf/amr.urdf`

| Part | Details |
|---|---|
| Base | `base_link`, differential drive: two wheels (`left_wheel_joint`, `right_wheel_joint`, separation 0.3 m, Ø 0.1 m) + front castor |
| LiDAR | `lidar` frame, 360 samples, 360°, 0.12–3.5 m, 10 Hz → `/scan` (`sensor_msgs/LaserScan`) |
| Gazebo plugins | `gazebo_ros_diff_drive`: subscribes to `/cmd_vel`, publishes `/odom` and TF `odom → base_link`. `gazebo_ros_ray_sensor` for the LiDAR |

TF tree: `map → odom → base_link → {lidar, left_wheel, right_wheel, castor_wheel}`. SLAM publishes `map → odom`.
(`amr.urdf.xacro` is an older, simpler version of the model and is not used by the launch files.)

## Install

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-robot-state-publisher \
  ros-humble-slam-toolbox ros-humble-cartographer-ros \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-turtlebot3-gazebo ros-humble-teleop-twist-keyboard

mkdir -p ~/nav_ws/src && cd ~/nav_ws/src
git clone https://github.com/fxyas/navigation_robot.git
cd ~/nav_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Verify simulation bring-up

In each new terminal, source the same ROS 2 installation and workspace before running ROS commands:

```bash
source /opt/ros/humble/setup.bash
source ~/nav_ws/install/setup.bash
```

With Gazebo running and the robot spawned, check the sensor and odometry streams before starting navigation:

```bash
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic echo /clock --once
ros2 run tf2_ros tf2_echo odom base_link
```

For the custom AMR, the LiDAR should publish at about 10 Hz and the odometry transform should update as the robot moves. Once SLAM is running, check `ros2 run tf2_ros tf2_echo map odom` as well. If scans arrive but TF lookups fail, verify the frame names and that the simulation nodes use the same clock. In the TurtleBot3 demo, use the robot's actual base frame if it differs from `base_link`.

## 1. Map the house with my robot (SLAM)

```bash
# terminal 1: Gazebo house world + robot
ros2 launch robot_description_pkg gazebo_house.launch.py

# terminal 2: SLAM, pick one
ros2 launch robot_description_pkg slam_toolbox.launch.py     # SLAM Toolbox + RViz
ros2 launch robot_description_pkg cartographer.launch.py     # Cartographer (start RViz yourself: rviz2)

# terminal 3: drive around
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# when the map looks complete
ros2 run nav2_map_server map_saver_cli -f ~/house_map
```

In RViz set **Fixed Frame** to `map` and add **Map** (`/map`), **LaserScan** (`/scan`) and **RobotModel**
(`/robot_description`). The SLAM Toolbox launch asks for a `slam_config.rviz` that isn't in the repo, so RViz
starts with its default layout.

The first start of the house world can take several minutes. Its furniture (`cafe_table`, `mailbox`,
`table_marble`, …) is downloaded from the online Gazebo model database into `~/.gazebo/models`, so the first
run needs internet. The robot only appears once the world has loaded.

Configs: `config/slam_toolbox_params.yaml` (mapping mode, `/scan`, frames `map`/`odom`/`base_link`, 0.05 m
resolution) and `config/amr_cartographer_config.lua` (2D, LiDAR only, `odom` from Gazebo).

## 2. Navigate with Nav2 (TurtleBot3)

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch navigation_pkg navigation.launch.py
```

This starts the TurtleBot3 world in Gazebo, Nav2 (`nav2_bringup`) with `config/tb3_map.yaml` and
`config/tb3_nav2_params.yaml` (AMCL, differential motion model), and RViz.

1. **2D Pose Estimate**: click where the robot is and drag toward its heading. The saved map was made with the
   robot's start pose as its origin, so at startup the robot is at (0, 0) on the map, facing +x.
2. **Nav2 Goal**: click a free spot and drag the heading. Nav2 plans a path and drives there.

## 3. Map the TurtleBot3 world (Cartographer)

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py     # terminal 1
ros2 launch navigation_pkg mapping.launch.py                  # terminal 2: Cartographer (config/turtlebot3_lds_2d.lua)
ros2 run teleop_twist_keyboard teleop_twist_keyboard          # terminal 3
ros2 run nav2_map_server map_saver_cli -f ~/tb3_map           # save
```

To navigate on your own map, replace `config/tb3_map.yaml` / `tb3_map.pgm` with it and rebuild (or use
`--symlink-install`).

## Repository layout

```
navigation_pkg/
  launch/navigation.launch.py     TurtleBot3 world + Nav2 + RViz on tb3_map
  launch/mapping.launch.py        Cartographer mapping for TurtleBot3
  config/                         tb3_map.{pgm,yaml}, tb3_nav2_params.yaml, turtlebot3_lds_2d.lua, RViz configs
robot_description_pkg/
  urdf/amr.urdf                   the robot (drive + LiDAR plugins)
  worlds/turtlebot3_house.world   house world; models/turtlebot3_house
  launch/gazebo_house.launch.py   Gazebo + robot_state_publisher + spawn
  launch/slam_toolbox.launch.py   SLAM Toolbox + RViz
  launch/cartographer.launch.py   Cartographer + occupancy grid
  config/                         slam_toolbox_params.yaml, amr_cartographer_config.lua
```

## Troubleshooting

| Symptom | Fix |
|---|---|
| Gazebo starts but the robot never appears | the house world is still downloading its models (first run, needs internet). Wait, or check `~/.gazebo/models` |
| `TURTLEBOT3_MODEL` error | `export TURTLEBOT3_MODEL=burger` in every terminal |
| Nav2 goal fails right away / "robot is out of bounds" | set the 2D Pose Estimate first. The robot starts at the map origin |
| No map in RViz | Fixed Frame `map`, Map display on `/map`, and drive the robot so SLAM gets scans |
| Robot doesn't move with teleop | teleop publishes `/cmd_vel`; check `ros2 topic info /cmd_vel` shows the Gazebo `diff_drive` subscriber |
