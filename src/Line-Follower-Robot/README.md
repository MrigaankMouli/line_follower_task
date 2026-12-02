# Line Follower Robot

A differential-drive robot follows a black rectangular track in Gazebo Harmonic. A downward-facing camera detects the track, and a ROS 2 Jazzy node steers the robot and publishes the detected line heading as a pose on ROS 2 and Gazebo Transport.

## Build and run

Use Ubuntu 24.04 with ROS 2 Jazzy, `rosdep`, and `colcon` installed. Place this repository in the `src/` directory of a ROS 2 workspace. From the workspace root, run the following in Bash.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select line_follower_robot
source install/setup.bash
ros2 launch line_follower_robot gazebo_launch.py
```

The launch starts Gazebo, spawns the robot on the track at world coordinates `(-1.4, 1.0)`, and starts the ROS–Gazebo bridge and controller. To load a different world, pass `world:=/absolute/path/to/world.sdf`.

## Inspect the line pose

In another terminal, source ROS and the workspace as above. Run either command while the robot is tracking the line.

```bash
# Gazebo Transport
gz topic -e -t /line_follower_node/line_pose

# ROS 2
ros2 topic echo /line_follower_node/line_pose
```

The topic carries `gz.msgs.Pose` in Gazebo and `geometry_msgs/msg/PoseStamped` in ROS 2. The pose uses the frame and timestamp from the latest `/odom` sample. Its position is the robot's odometry position, and its orientation is a yaw-only quaternion whose +X axis points along the detected line. Coordinates are relative to `odom`. The pose stream pauses when there is no valid line detection or before the first odometry sample arrives. [ROS–Gazebo bridge message types](https://github.com/gazebosim/ros_gz/tree/jazzy/ros_gz_bridge#readme)

| ROS 2 topic | Role |
| --- | --- |
| `/camera/image_raw` | Downward-facing camera image |
| `/odom` | Robot position and heading in `odom` |
| `/line_follower_node/line_pose` | Detected heading as a pose, bridged to the same topic in Gazebo |
| `/line_follower_node/line_direction` | The same heading as a unit vector in `odom` |
| `/cmd_vel` | Robot velocity commands |

If the pose topic is quiet, check that the simulation is playing and that `/odom` and `/camera/image_raw` are receiving messages. If both are active, check that a dark track segment is visible under the camera.

## Detection and steering

The detector thresholds the camera image and fits the principal axis of the largest connected dark region. Image up and left correspond to the robot's forward and left directions. The controller adds the robot's odometry yaw to get the line heading, then applies a lateral correction for steering. If the line is lost, the robot stops moving forward and turns in the direction of the last nonzero steering error, defaulting to the left.

The controller reads these ROS parameters at startup. To change them for a simulation run, add the overrides to the controller's `parameters` list in [gazebo_launch.py](launch/gazebo_launch.py).

| Parameter | Default | Effect |
| --- | ---: | --- |
| `linear_speed` | 0.12 | Maximum forward speed in m/s |
| `kp` | 2.5 | Proportional steering gain |
| `kd` | 0.3 | Gain on the change in heading error per camera frame |
| `black_threshold` | 90 | Grayscale values below this cutoff count as dark pixels |
| `lateral_gain` | 1.5 | Steering response to the line's sideways offset in the image |
| `max_turn_speed` | 1.8 | Angular speed limit while tracking, in rad/s |
| `lost_line_turn_speed` | 0.6 | Angular speed while searching for the line, in rad/s |

## Package layout

| Path | Purpose |
| --- | --- |
| [launch/gazebo_launch.py](launch/gazebo_launch.py) | Starts Gazebo and the ROS nodes |
| [config/bridge_config.yaml](config/bridge_config.yaml) | Maps ROS topics to Gazebo Transport |
| [worlds/line_world.sdf](worlds/line_world.sdf) | Defines the floor and track geometry |
| [urdf/robot.urdf.xacro](urdf/robot.urdf.xacro) | Defines the robot, camera, and drive plugins |
| [line_follower_robot/](line_follower_robot/) | Contains line detection, steering, and ROS publishers |
