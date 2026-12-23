# jetrover_bringup

## Role

Coordinates the collection mission from exploration to the final return. The mission manager selects a target, hands base control between Nav2 and visual alignment, and schedules grasp, carry and placement.

## Key files

| File | Role |
|---|---|
| [collect.launch.py](launch/collect.launch.py) | Connects navigation, detection, the policy server, the mission manager and the velocity gate. |
| [bringup_config.py](scripts/bringup_config.py) | Resolves the environment profile and prepares per-run configuration. |
| [isaac.yaml](config/isaac.yaml) · [real.yaml](config/real.yaml) | Define topic and frame mappings, approach parameters and manipulation settings. |
| [mission_core.py](scripts/mission_core.py) | Defines mission transitions, target windows and velocity selection rules. |
| [mission_manager.py](scripts/mission_manager.py) | Translates ROS events into mission decisions and runs the selected stages. |
| [velocity_gate.py](scripts/velocity_gate.py) | Publishes the selected velocity command to the base. |

## Design and behavior

- **State and execution.** `Mission` returns actions such as stopping exploration or navigating to a landmark. The manager handles ROS calls and process lifetimes.
- **Target selection.** Once the bin is mapped, the manager selects among the remaining requested classes. It publishes the chosen observation on `/vision/collection_target`.
- **Navigation handoff.** A live detection during exploration can trigger alignment after exploration stops. During a landmark drive, the manager waits for the navigation result before aligning.
- **Exclusive velocity control.** `VelocitySelection` clears the previous command on a source change. The gate forwards only the active source and publishes zero velocity in hold mode or when the selection or command expires.

## License

The project code and configuration in this package are licensed under [AGPL-3.0-only](LICENSE).
