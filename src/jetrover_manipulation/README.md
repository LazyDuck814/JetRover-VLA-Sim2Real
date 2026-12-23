# jetrover_manipulation

## Role

Converts wrist images, joint feedback and a task instruction into arm and gripper commands. SmolVLA generates the grasp motion, while dedicated controllers handle the carry pose and bin placement.

## Key files

| File | Role |
|---|---|
| [grasp.launch.py](launch/grasp.launch.py) · [isaac.yaml](config/isaac.yaml) | Define the standalone policy server and grasp client configuration. |
| [policy_server.py](scripts/policy_server.py) | Loads SmolVLA and returns action chunks over HTTP. |
| [grasp_client.py](scripts/grasp_client.py) | Schedules predictions, publishes joint targets and tracks the return to HOME. |
| [travel_pose.py](scripts/travel_pose.py) | Sets the wrist angle for driving and optionally commands the gripper. |
| [place_client.py](scripts/place_client.py) · [bin_drop_isaac.yaml](config/bin_drop_isaac.yaml) | Handle the carry pose and fit the release trajectory to the measured bin position. |
| [place_plan.py](scripts/place_plan.py) · [place_geometry.py](scripts/place_geometry.py) | Interpolate motion segments and evaluate gripper pose and floor clearance. |

## Design and behavior

- **Action representation.** Each prediction contains 50 steps. Each step specifies five arm joint targets and one gripper target in radians.
- **Asynchronous control.** At 30 Hz, the client requests another chunk with 12 steps remaining. It skips as many leading steps in the new chunk as it executed while the request was in flight.
- **ReturnHold.** In simulation, the client tracks gripper opening, departure from HOME and closure. Once measured and commanded arm positions are both within 0.08 rad of HOME, it ends inference and holds the gripper at 0.5 rad.
- **Bin placement.** In Isaac Sim, `fit_bin_reach` sets the gripper pad center 52 mm beyond the measured front wall. Numerical inverse kinematics generates seven waypoints for a vertical descent at constant X before release.
- **Hardware boundary.** [real_arm_adapter.py](scripts/real_arm_adapter.py) and [servo_mapping.py](scripts/servo_mapping.py) isolate servo communication and calibration from the policy client.

## License

The project code and configuration in this package are licensed under [AGPL-3.0-only](LICENSE).
