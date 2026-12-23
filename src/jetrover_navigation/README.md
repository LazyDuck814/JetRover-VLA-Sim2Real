# jetrover_navigation

## Role

Builds a map from LiDAR scans and drives the rover through unexplored space. The frontier bridge also handles explicit goals for mapped objects, the collection bin and the starting pose.

## Key files

| File | Role |
|---|---|
| [navigation.launch.py](launch/navigation.launch.py) | Connects SLAM Toolbox, Nav2 servers and velocity smoothing. |
| [exploration.launch.py](launch/exploration.launch.py) | Starts the bundled frontier explorer and the JetRover bridge. |
| [frontier_bridge.py](scripts/frontier_bridge.py) | Coordinates exploration requests, Nav2 actions and mission status. |
| [exploration_core.py](scripts/exploration_core.py) | Extracts planar poses from transforms and stores the HOME pose. |
| [scan_filter.py](scripts/scan_filter.py) · [isaac_slam.yaml](config/isaac_slam.yaml) | Filter simulated scans and configure online mapping. |
| [frontier_ros2_isaac.yaml](config/frontier_ros2_isaac.yaml) | Configures frontier selection for the simulated environment. |
| [nav2_isaac.yaml](config/nav2_isaac.yaml) | Defines costmaps, planning, path tracking and speed limits. |

## Design and behavior

- **Mapping.** In Isaac Sim, the scan filter converts `/scan_raw` into `/scan`. SLAM Toolbox uses the filtered scans and frame transforms to update `/map`.
- **Exploration.** The bridge controls the [frontier_exploration_ros2 fork](../third_party/frontier_exploration_ros2/JETROVER_CHANGES.md) through its `ControlExploration` service. The explorer selects goals along the boundary between free and unknown space.
- **Goal ownership.** The bridge waits for the explorer to report idle before dispatching an explicit `NavigateToPose` goal. It reports progress on `/navigation/state` and reuses the saved map pose for the return trip.
- **Path execution.** Smac State Lattice plans the path. Regulated Pure Pursuit tracks it, and the velocity smoother feeds the navigation input of the bringup velocity gate.

## License

Original code and configuration are licensed under [AGPL-3.0-only](LICENSE). Portions derived from the [Hiwonder JetRover ROS 2 example](https://github.com/Hiwonder/JetRover/tree/3011e4f05d8458ebb14be695aa7362cb86356789/src) retain the [MIT notice](LICENSE.Hiwonder). Retain that notice when redistributing those portions. The bundled [frontier_exploration_ros2](../third_party/frontier_exploration_ros2/LICENSE) is licensed under Apache-2.0.
