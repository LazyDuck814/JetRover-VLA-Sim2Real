# jetrover_navigation

This package builds a 2D map while JetRover explores an unknown room. It connects SLAM Toolbox, Nav2 and frontier exploration to the collection mission. A frontier is the boundary between observed free space and an unexplored part of the map.

## From scans to motion

- [scan_filter.py](scripts/scan_filter.py) processes the simulated LiDAR stream from `/scan_raw` and publishes `/scan`. SLAM Toolbox uses the scan and robot transforms to update `/map`.
- The frontier explorer selects goals along the edge of known space. Exploration uses the bundled [frontier_exploration_ros2 fork](../third_party/frontier_exploration_ros2/JETROVER_CHANGES.md).
- [frontier_bridge.py](scripts/frontier_bridge.py) exposes exploration controls to the mission manager. It also records the starting pose and sends landmark and return goals through Nav2's `/navigate_to_pose` action.
- Nav2 plans with Smac State Lattice, follows the path with Regulated Pure Pursuit and smooths the velocity commands. During a collection mission, the [bringup velocity gate](../jetrover_bringup/scripts/velocity_gate.py) routes the output to the base.

The [exploration launch](launch/exploration.launch.py) starts the bundled frontier explorer and the JetRover bridge. The bridge owns the HOME pose and handles landmark goals. In the [hardware profile](../jetrover_bringup/config/real.yaml), the LiDAR publishes `/scan` directly, the simulated scan filter is disabled and the base frame is `base_footprint`. Hardware navigation still needs validation on the robot.

## Standalone inspection in Isaac Sim

Start the simulator and ROS 2 Bridge first. The default configuration expects simulation time, LiDAR scans, odometry and transforms linking `odom`, `base_link` and the LiDAR frame. Use a sourced ROS 2 Jazzy workspace with SLAM Toolbox, Nav2 and the bundled frontier package installed.

```bash
ros2 launch jetrover_navigation exploration.launch.py auto_start:=false
```

This starts the navigation stack and leaves exploration idle. In another sourced terminal, check the map and bridge state before requesting movement.

```bash
ros2 topic info /map
ros2 topic echo /navigation/state --once
ros2 service call /navigation/start_exploration std_srvs/srv/Trigger '{}'
ros2 service call /navigation/stop_exploration std_srvs/srv/Trigger '{}'
```

Run the start and stop commands separately. For mapping and Nav2 alone, use [navigation.launch.py](launch/navigation.launch.py). The integrated mission already starts navigation and sets `start_navigation:=false` on the exploration launch to avoid duplicate servers.

## Mission interfaces

| Interface | Meaning |
|---|---|
| `/navigation/landmark_goal` | Stamped approach pose for a mapped object or bin |
| `/navigation/home` | Starting pose recorded by the bridge |
| `/navigation/return_home` | Trigger service to request navigation back to that pose |
| `/navigation/state` | Bridge status used to track transitions and goal completion |

Both default collection profiles set the object waypoint 0.55 m from its landmark and the bin waypoint 0.70 m from its landmark. The navigation goal leaves room for the [vision controller](../jetrover_vision/) to perform final alignment. The distance between the waypoint and the landmark differs from the wrist camera's grasp distance.

## Configuration sources and licensing

The SLAM and Nav2 integration draws on the [Hiwonder JetRover ROS 2 example](https://github.com/Hiwonder/JetRover/tree/3011e4f05d8458ebb14be695aa7362cb86356789/src). The [MIT notice](LICENSE.Hiwonder) applies to the Hiwonder-derived portions. Retain this notice when redistributing those portions. The team's original code and configuration are licensed under [AGPL-3.0-only](LICENSE). The [frontier explorer](../third_party/frontier_exploration_ros2/LICENSE) carries its own Apache-2.0 license.

## Configuration

Use [isaac_slam.yaml](config/isaac_slam.yaml) for mapping, [nav2_isaac.yaml](config/nav2_isaac.yaml) for planning, costmaps and control, and [frontier_ros2_isaac.yaml](config/frontier_ros2_isaac.yaml) for frontier exploration. The [static validator](tools/validate_static.py) checks configuration and routing without driving the rover.
