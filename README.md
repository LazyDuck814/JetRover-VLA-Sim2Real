# JetRover VLA · Sim-to-Real

**English** · [한국어](README.ko.md)

JetRover explores an unmapped room, finds the requested blocks, picks them up one at a time and drops them into a collection bin. **Nav2** drives to mapped targets, **YOLO26n** and wrist depth guide the final approach, and **SmolVLA** generates the grasp motion.

**Demonstrated in Isaac Sim** · Physical JetRover validation is pending.

[Demo](#demo) · [System](#system) · [Training](#training) · [Results](#results) · [Run](#run) · [Hardware](#hardware)

## Demo

![JetRover collecting blocks in Isaac Sim, with wrist detections and the RViz map](media/demo.gif)

The top views show the rover, its wrist camera and the room. Below, follow the detection box and the planned path as the map expands.

> The recording and measurements come from the presentation build. In the public simulation code, SmolVLA continues to predict arm and gripper targets during the lift and return to HOME. The published timings have not been remeasured on this revision.

## System

<details>
<summary>View system flow</summary>

```mermaid
flowchart TD
    L[2D LiDAR] --> S[SLAM Toolbox]
    S --> F[Frontier exploration]
    F --> N[Nav2]
    C[Wrist RGB-D] --> Y[YOLO26n + depth]
    Y --> M[Landmarks in map frame]
    M --> B[Mission manager]
    B -->|Known goal| N
    B -->|Live target| A[Visual alignment]
    N -->|Waypoint reached| A
    Y --> A
    A -->|Object| G[SmolVLA grasp]
    G --> T[Carry pose]
    T -->|Bin waypoint| N
    A -->|Bin| P[IK placement]
    P -->|Next target or return| B
```

</details>

| ROS 2 package | Responsibility |
|---|---|
| [bringup](src/jetrover_bringup/README.md) | Selects the target, coordinates stages and switches the base between Nav2 and visual control. |
| [navigation](src/jetrover_navigation/README.md) | Builds the map, selects frontiers and follows paths with Smac State Lattice and Regulated Pure Pursuit. |
| [vision](src/jetrover_vision/README.md) | Projects detections into the map and aligns the base using image position and depth. |
| [manipulation](src/jetrover_manipulation/README.md) | Runs the policy server, executes joint commands and plans bin placement. |

### From discovery to release

1. **Explore and remember.** A box fully inside the image by one pixel can enter the map when depth and a valid transform are available. The mission waits for a mapped bin before selecting a block.
2. **Choose when to switch.** During exploration, a live target can trigger direct alignment. In simulation the box must clear the left, right and top edges by 10% for blocks or 3% for the bin. For a known target, the rover finishes the Nav2 waypoint first, even if the camera sees it en route.
3. **Align and grasp.** Horizontal box error controls turning. The wrist lowers into the pickup pose, then camera depth guides braking toward **297 mm**. A wrist RGB frame, six joint positions and a task instruction go to SmolVLA.
4. **Deliver.** In simulation the base targets a bin front wall **250 mm** ahead in the base frame. If the wall disappears at close range, odometry estimates the remaining distance. The arm uses inverse kinematics to reach **52 mm** inside the rim, lower the gripper, release and retract.

## Training

### Object detection

We collected 300 additional wrist images during approach runs (6 classes × 5 paths × 10 frames). Splitting by path kept frames from the same run together (240 training, 60 validation). We labeled boxes manually and merged them with the red cube data.

**YOLO26n validation** · 150 images, 145 objects, seven classes including the bin.

| Precision | Recall | mAP50 | mAP50–95 |
|---:|---:|---:|---:|
| 90.6% | 96.6% | 98.3% | 84.7% |

Blue cubes had the lowest recall (80.0% across 15 instances). More blue cube approaches are a priority for the next data collection run.

### Grasp demonstrations

We fixed the object center at **X = 255 mm, Y = 0** in the training setup and varied yaw so the wrist could learn to align with the short side of a rectangular brick. This training coordinate is separate from the camera's stopping depth.

| Objects | Yaw angles | Recordings |
|---|---|---:|
| Red, blue and green cubes | 0°, ±15°, ±30°, +45° | 18 |
| White, yellow and black bricks | 0°, ±15°, ±30°, ±45° | 21 |

The two 45° orientations are equivalent for square cubes. Each of the six 0° demonstrations appears four times and the remaining 33 appear once. **39 recordings → 57 episodes → 26,653 frames.**

At each 30 Hz timestamp, we paired the latest available wrist image and joint state with the target joint command and the task instruction. Using only samples at or before that timestamp avoids leaking future observations. We exported the same episodes to LeRobot for SmolVLA and VLA-0-Smol, and to per-episode HDF5 files for TinyVLA.

### Policy comparison

All three models trained for 20,000 optimizer steps. Different batch sizes change the number of samples seen, and the losses measure different objectives.

| Model | Action generation | Batch | Loss at 20k |
|---|---|---:|---:|
| SmolVLA | Flow matching · 50 steps | 64 | 0.000999 |
| TinyVLA | Diffusion policy | 16 | 0.052100 |
| VLA-0-Smol | Autoregressive tokens (0–511) · 8 steps | 16 | 0.000873 |

![Training loss for three VLA policies over 20,000 steps](media/fig_training_loss_20k.png)

## Results

### Which policy finished the grasp sooner?

**White brick · 20k checkpoints · three trials per timed condition.** Values are mean simulation seconds for grasping and returning the arm to HOME. Exploration and transport are excluded.

| Model | Sync | Async | Streaming async |
|---|---:|---:|---:|
| **SmolVLA** | 19.72 s | **19.55 s** | — |
| VLA-0-Smol | 30.97 s | 29.50 s | 24.62 s |

TinyVLA failed to grasp at both 10k and 20k steps, so it has no completion time. SmolVLA streaming was not tested.

- **SmolVLA** predicts 50 rows of six targets (five arm joints and the gripper) in radians. At 30 Hz, the client requests the next chunk with 12 rows left and skips rows that overlap commands already executed. Asynchronous execution saved 0.17 s on average.
- **VLA-0-Smol** requested the next eight-step chunk with two steps left. Streaming let the client use a complete action before the full chunk arrived. This reduced average time by 6.35 s (20.5%) against its synchronous baseline.

### What changed after optimization?

**Black brick · asynchronous SmolVLA · three trials per configuration.** Model compute time and simulated arm motion use different clocks. The first compilation took 22.2 s and is excluded from the comparison.

| SmolVLA | Compute / chunk | Grasp + return |
|---|---:|---:|
| Async | 270 ms | 18.53 s |
| + `torch.compile` | 116 ms | 18.27 s |
| **+ `torch.compile` + TF32** | **109 ms** | **17.89 s** |

**Selected configuration** — asynchronous SmolVLA, 50-step chunks, 12-step prefetch, 10 denoising iterations, all visual tokens, compiled denoising with TF32 and the checkpoint's decoder precision.

<details>
<summary>Other experiments and trade-offs</summary>

- **Decoder precision.** In a separate SmolVLA trial series, peak VRAM was 1,856 MiB at default precision, 1,760 MiB with BF16, 1,746 MiB with FP8 and 1,726 MiB with INT8. INT8 introduced pauses and reversals during descent.
- **Speculative decoding.** Three n-gram draft tokens increased VLA-0-Smol command wait time from 8.11 to 16.46 wall-clock seconds. Simulated completion time rose from 24.62 to 28.67 s.
- **Memory.** The vLLM BF16 setup for VLA-0-Smol peaked at 23,284 MiB. These measurements include runtime allocations and depend on the serving configuration.

</details>

## Run

The repository contains ROS 2 runtime packages, a demo and evaluation results. To reproduce the mission, supply your own Isaac Sim scene, robot assets and trained checkpoints. Training datasets and the comparison pipelines are excluded.

1. Connect Isaac Sim's ROS 2 Bridge to a ROS 2 Jazzy workspace with SLAM Toolbox, Nav2 and the package dependencies installed. Start the scene with LiDAR, RGB-D, joint states, transforms and the simulation clock available.
2. Place the seven-class YOLO checkpoint at `src/jetrover_vision/weights/best.pt` before building. The detector interpreter needs Ultralytics and ROS 2 Python packages.
3. Set the interpreter and checkpoint paths in [isaac.yaml](src/jetrover_bringup/config/isaac.yaml). The policy interpreter needs CUDA-enabled PyTorch and LeRobot 0.4.3. For standalone grasp tests, also check the [arm configuration](src/jetrover_manipulation/config/isaac.yaml).

| Key | Default |
|---|---|
| `vision_python` | `/opt/jetrover/.venv-vision/bin/python` |
| `policy_python` | `/opt/jetrover/.venv-smolvla/bin/python` |
| `checkpoint` | `/opt/jetrover/models/smolvla/020000/pretrained_model` |

Run from the workspace root in Bash. This starts simulated motion for two requested classes. Omit `objects` to return after one collection cycle.

```bash
source /opt/ros/jazzy/setup.bash
chmod +x src/jetrover_bringup/scripts/{mission_manager,velocity_gate,drive_watchdog,check_real_drive,runtime_diagnostics,console_filter}.py
chmod +x src/jetrover_manipulation/scripts/{policy_server,grasp_client,place_client,real_arm_adapter,travel_pose}.py
chmod +x src/jetrover_navigation/scripts/{scan_filter,check_slam,check_navigation,capture_navigation,collision_retreat,request_home,frontier_bridge,map_padding}.py
chmod +x src/jetrover_vision/scripts/{detector,align_target}.py
colcon build --symlink-install --packages-up-to jetrover_bringup
source install/setup.bash
ros2 launch jetrover_bringup isaac_collect.launch.py objects:=blacklego,yellowlego execute:=true
```

The [mission configuration](src/jetrover_bringup/README.md) accepts one to six distinct labels from `blacklego`, `yellowlego`, `whitelego`, `redblock`, `blueblock` and `greenblock`.

## Hardware

The [ROS 2 Humble profile](src/jetrover_bringup/config/real.yaml) connects the mission to vendor drivers and a [servo adapter](src/jetrover_manipulation/scripts/real_arm_adapter.py). A [hardware bin trajectory](src/jetrover_manipulation/config/bin_drop_real.yaml) is now implemented. Its geometry and clearances still need physical calibration.

- [x] Demonstrate exploration, collection, delivery and return in Isaac Sim.
- [ ] Calibrate camera-to-arm transforms, servo pulses and release height on JetRover.
- [ ] Verify that the block stays in the gripper. A HOME event confirms arm position only. The 60-second grasp deadline can trigger a return even with an empty gripper.
- [ ] Repeat fixed layouts and yaw angles, recording stopping error, retained grasps and successful deliveries separately.

## Sources and licensing

- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/config/mapper_params_online_sync.yaml), [Nav2](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/params/nav2_params.yaml) and [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) informed mapping, navigation and early exploration work.
- Portions derived from the [Hiwonder JetRover examples](https://github.com/Hiwonder/JetRover/tree/3011e4f05d8458ebb14be695aa7362cb86356789/src) retain the [MIT notice](src/jetrover_navigation/LICENSE.Hiwonder). Copyright (c) 2026 Hiwonder.
- The bundled [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2/tree/11864e4ac6789dc81fd71bad51e43339c01deca2) includes [JetRover modifications](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md) under [Apache-2.0](src/third_party/frontier_exploration_ros2/LICENSE).
- Install [Ultralytics YOLO](https://www.ultralytics.com/license) and [LeRobot](https://github.com/huggingface/lerobot) separately. The grasp policy builds on [SmolVLA](https://huggingface.co/lerobot/smolvla_base).

Original code and configuration in the four JetRover packages are licensed under [GNU AGPL v3.0](LICENSE) (`AGPL-3.0-only`). The demo and training plot are excluded from this code license.
