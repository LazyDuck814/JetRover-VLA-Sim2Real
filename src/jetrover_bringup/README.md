# jetrover_bringup

This package coordinates a collection mission across three ROS 2 packages. It decides when to explore, which target to pursue, and when to transfer control from navigation to camera-guided alignment. In Isaac Sim, exploration can start while SmolVLA loads. The hardware profile waits for the policy server before starting exploration.

## Mission flow

1. [Navigation](../jetrover_navigation/) builds a map and sends the rover toward unexplored space.
2. [Vision](../jetrover_vision/) reports live detections and mapped landmarks. The manager waits for a mapped bin before selecting an object from the requested classes.
3. The rover can align directly with a newly observed target during exploration. After a drop, the manager sends a known remaining target to Nav2. It waits for the waypoint result before starting visual alignment, even when the target comes into view en route.
4. [Manipulation](../jetrover_manipulation/) runs the grasp policy and prepares the arm for transport. The rover then approaches the collection bin and runs the placement sequence.
5. After release, the manager selects the next object, resumes exploration or requests a return to the starting pose.

Both profiles limit grasping to 60 seconds and hold the gripper at 0.5 rad after the arm returns to HOME. The deadline uses simulation time in Isaac Sim and system time on hardware. On timeout the manager stops the grasp client and commands an arm return. After a confirmed return it continues transport. This sequence does not verify that the gripper holds an object. With collection disabled, the rover returns to its starting position without releasing the gripper.

## Run a simulated mission

Build and source the workspace as described in the [project README](../../README.md). Start the Isaac Sim scene and ROS 2 Bridge. Check the Python interpreters, checkpoint path and output directory in [isaac.yaml](config/isaac.yaml) before launching.

```bash
ros2 launch jetrover_bringup collect.launch.py \
  environment:=isaac objects:=blacklego,yellowlego execute:=true
```

The example enables motion and requests two classes. Set `objects` to one to six distinct labels from `blacklego,yellowlego,whitelego,redblock,blueblock,greenblock`. The rover completes one drop sequence per requested class before returning home. The bin is detected separately. The [common launch file](launch/collect.launch.py) starts the navigation stack, detector, velocity gate and mission manager. It starts the policy server when `start_model_server` is enabled. Avoid launching duplicate instances of those components.

## Base command routing

[velocity_gate.py](scripts/velocity_gate.py) forwards commands from the source selected by the mission manager. The following topic names come from the Isaac Sim configuration.

| Topic | Purpose |
|---|---|
| `/jetrover_bringup/navigation_velocity` | Smoothed Nav2 commands |
| `/jetrover_bringup/approach_velocity` | Close-range alignment commands |
| `/mission/velocity_source` | Selection of the active command source |
| `/cmd_vel` | Output to the simulated base |

For a handoff issue, inspect the selected source alongside both velocity inputs. [mission_manager.py](scripts/mission_manager.py) handles ROS events and stage processes. [mission_core.py](scripts/mission_core.py) contains mission decisions, and [bringup_config.py](scripts/bringup_config.py) prepares the per-run configuration.

## Hardware setup

The [hardware launch](launch/real_hardware.launch.py) starts the vendor controller, camera, LiDAR and drive watchdog. Source the vendor workspace and verify `need_compile`, `DEPTH_CAMERA_TYPE` and `LIDAR_TYPE`. The vendor packages `controller`, `peripherals`, `ros_robot_controller_msgs` and `servo_controller_msgs` are needed for hardware. Isaac Sim supplies its own sensor and actuator interfaces.

Use separate terminals for the drivers and the mission. The first command starts the hardware drivers. The second starts mission components with automatic collection disabled.

```bash
ros2 launch jetrover_bringup real_hardware.launch.py
```

```bash
ros2 launch jetrover_bringup collect.launch.py environment:=real execute:=false rviz:=false
```

The real profile starts RViz by default. Use `rviz:=false` on a headless robot. The [console wrapper](launch/collect_auto.launch.py) calls the same mission launch and records diagnostics.

[real.yaml](config/real.yaml) maps the same mission to hardware topics, including `/controller/cmd_vel` and `/jetrover/arm/commands`. The hardware configuration targets ROS 2 Humble. Physical collection and release remain unverified.

The hardware profile selects [bin_drop_real.yaml](../jetrover_manipulation/config/bin_drop_real.yaml). The collection stage measures the bin wall in `base_footprint` and passes the stopped X position to the arm controller. Clearing `collection.drop_config` disables automatic release. Verify the bin geometry, camera transform and servo calibration before enabling motion.

## License

The project code and configuration in this package are licensed under [AGPL-3.0-only](LICENSE).
