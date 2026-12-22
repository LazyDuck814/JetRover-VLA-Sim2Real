# jetrover_manipulation

This package connects a SmolVLA grasp policy to JetRover's five arm joints and gripper. The policy generates the pickup motion. Separate controllers manage travel posture, bin placement and the hardware servo interface.

## From observation to joint commands

1. [grasp_client.py](scripts/grasp_client.py) reads wrist RGB frames and measured joint positions. It sends the image, joint vector and task instruction to a local HTTP server.
2. [policy_server.py](scripts/policy_server.py) loads the LeRobot checkpoint, prepares the inputs and predicts a chunk of actions. With the [standalone Isaac configuration](config/isaac.yaml), each prediction contains 50 time steps with six target positions per step.
3. The client publishes joint targets at 30 Hz. In asynchronous mode it requests another chunk when 12 steps remain and accounts for commands already executed while waiting for the prediction.

The six entries in each row are joint targets in radians.

```text
[joint1, joint2, joint3, joint4, joint5, r_joint]
```

The last value controls gripper opening. In Isaac Sim, the ROS client reads `/camera/color/image_raw`, `/joint_states` and `/clock`, then publishes `sensor_msgs/JointState` messages on `/arm_joint_commands` when execution is enabled.

## Check inference without moving the arm

Set `checkpoint` to the trained SmolVLA directory and `policy_python` to an interpreter with CUDA-enabled PyTorch and LeRobot 0.4.3. The policy server receives its checkpoint path from the selected configuration. Both mission profiles enable asynchronous inference, `torch.compile` and TF32. The decoder keeps its checkpoint precision. The ROS interpreter must have access to the ROS 2 message packages. Check the output path and make sure the simulator is publishing images and joint states.

```bash
ros2 launch jetrover_manipulation grasp.launch.py execute:=false
```

The standalone launch starts the server, waits for readiness and runs one prediction without publishing arm commands. It defaults to `127.0.0.1:8096`. During a full mission, [bringup](../jetrover_bringup/launch/collect.launch.py) starts the server separately and launches the client at the grasp stage.

## Return and placement

In the public Isaac Sim controller, the policy continues to supply arm and gripper targets during the lift and return. After an open–close sequence away from HOME, the client checks that both measured and commanded arm positions are within 0.08 rad of HOME. It then ends inference and sets a 0.5 rad gripper target. Joint feedback alone cannot confirm that an object is still held.

[place_plan.py](scripts/place_plan.py) and [place_geometry.py](scripts/place_geometry.py) handle placement planning. Both profiles use [place_client.py](scripts/place_client.py) with `--bin-drop`. The base targets the front wall at 250 mm and supplies the measured stopping distance. The two arm trajectories use different geometry.

| Profile | Inset from front wall | Height above floor before descent | Release height |
|---|---:|---:|---:|
| [Isaac Sim](config/bin_drop_isaac.yaml) | 52 mm | 202 mm | 145 mm |
| [Hardware](config/bin_drop_real.yaml) | 50 mm | 220 mm | 170 mm |

The standalone [place launch](launch/place.launch.py) exercises a separate floor placement in simulation. Collection uses the bin sequence.

## Hardware interface

[real_arm_adapter.py](scripts/real_arm_adapter.py) bridges the ROS joint interface and the hardware servo controller. [servo_mapping.py](scripts/servo_mapping.py) applies the calibration in [servo_real.yaml](config/servo_real.yaml). The real controller coordinates closing with lift and retains a 0.5 rad hold target (540 pulses with the supplied calibration). The integrated mission uses a 60-second grasp deadline in both profiles. Hardware grasp and release have not been validated.

## Hardware bin placement

The [hardware profile](config/bin_drop_real.yaml) uses a nominal 140 mm rim and a shoulder axis 30 mm ahead of the base origin. Measure these offsets, the clear opening and the camera transform on the actual robot before powered operation. The dimensions are starting estimates.

The controller adds 50 mm to the measured front-wall X, reaches 220 mm above the floor, lowers to 170 mm, opens the gripper and lifts clear before returning to the travel pose. It uses the arm link model and joint feedback. The calculated endpoint is the fingertip reference, so a carried object's size and overhang affect clearance.

From the workspace root, check a sample measurement without publishing commands:

```bash
python3 src/jetrover_manipulation/scripts/place_client.py \
  --config src/jetrover_manipulation/config/bin_drop_real.yaml \
  --bin-drop --bin-front-x 0.250
```

This checks trajectory continuity and joint limits only. It cannot establish physical clearance or successful release. Keep the two bin distance settings in sync when changing the approach target.

## License

The project code and configuration in this package are licensed under [AGPL-3.0-only](LICENSE).
