# BCN3D Moveo ROS 2 workspace

ROS 2 Lyrical workspace for the BCN3D Moveo, a 3D-printed 5-DOF arm with a parallel gripper and a ZED Mini camera on its base. It runs in Gazebo Sim with MoveIt 2. A depth-image perception pipeline finds the objects on the table, and behavior trees sequence the tasks by calling motion and detection action servers.

The robot is the BCN3D Moveo described in the [Growbotics BCN3D Moveo project](https://robotics.growbotics.ai/projects/hardware/bcn3d-moveo/overview).

## Packages

| Package | Contents |
|---|---|
| `bcn_description` | URDF/xacro and meshes |
| `bcn_moveit_config` | MoveIt configuration (SRDF, kinematics, controllers) |
| `bcn_gazebo` | Table world, camera sensor, standalone Gazebo simulation |
| `bcn_perception` | Table and object detection from the depth image, `detect_object` action server |
| `bcn_perception_interfaces` | `DetectObject` action |
| `bcn_manipulation` | MoveIt action servers `move_to_named_state` and `move_to_pose` |
| `bcn_manipulation_msgs` | `MoveToNamedState` and `MoveToPose` actions |
| `bcn_behavior` | Behavior tree executor (`execute_tree` action) and BT plugins |
| `bcn_gazebo_moveit_bringup` | One launch file that starts everything |
| `external/` | BehaviorTree.CPP and BehaviorTree.ROS2 (git submodules) |

## Build

```bash
git submodule update --init
source /opt/ros/lyrical/setup.bash
make build
source install/setup.bash
```

## Bring up everything

This starts Gazebo, the controllers, MoveIt, the perception pipeline, the action servers and the behavior tree executor:

```bash
ros2 launch bcn_gazebo_moveit_bringup bcn_gazebo_moveit.launch.py rviz:=false use_sim_time:=true
```

Use `rviz:=true` (the default) to open RViz with the MotionPlanning panel. The launch file already sets simulated time on every node.

## Test

In a second terminal (after `source install/setup.bash`), run the test tree. It opens the gripper, moves the arm to a pose above the table, detects the object on the table, closes the gripper and returns to `home`:

```bash
ros2 action send_goal /execute_tree btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: test_pick}"
```

The trees the executor loads are in `src/bcn_behavior/config/trees`. `target_tree` is the `ID` of a `<BehaviorTree>` in those files.

## Demo

The `detect_and_pick` tree in the simulation (slowed down):

<video src="https://github.com/MARIANOCEREDA/bcn3d_moveo_manipulation/raw/main/src/bcn_behavior/doc/bt_detect_and_pick_slow.webm" controls muted loop width="800"></video>

If the video doesn't play, [download it](src/bcn_behavior/doc/bt_detect_and_pick_slow.webm).
