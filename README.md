# JetRover VLA · Sim-to-Real

**English** · [한국어](README.ko.md)

JetRover explores an unmapped room, picks up the requested blocks one at a time and delivers them to a collection bin. We integrated ROS 2 navigation, wrist-mounted RGB-D sensing and SmolVLA grasping in **NVIDIA Isaac Sim**.

![JetRover collecting blocks in Isaac Sim and RViz](media/demo.gif)

## How JetRover collects blocks

1. **Explore and locate.** JetRover builds a LiDAR map and records the positions of blocks and the bin. During exploration, it can turn directly toward a newly spotted target. For a previously mapped target, Nav2 finishes the drive to a nearby waypoint before visual alignment begins.
2. **Align and grasp.** The rover steers using the center of the detection box and slows as wrist camera depth approaches 297 mm. SmolVLA uses the RGB image, joint positions and task instruction to control the arm and gripper.
3. **Deliver and repeat.** The rover measures the bin's front wall. Inverse kinematics places the gripper above the opening, then lowers it for release. The rover continues to the next block or returns to its starting position.

### ROS 2 packages

| Package | Function |
|---|---|
| [bringup](src/jetrover_bringup/README.md) | Target selection and mission control |
| [navigation](src/jetrover_navigation/README.md) | LiDAR SLAM, frontier exploration and Nav2 navigation |
| [vision](src/jetrover_vision/README.md) | YOLO26n detection, landmark mapping and RGB-D alignment |
| [manipulation](src/jetrover_manipulation/README.md) | Asynchronous SmolVLA grasping and inverse kinematics for bin placement |

<details>
<summary>System diagram</summary>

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

## YOLO26n detection

We trained YOLO26n to detect six block classes and the collection bin. We added 300 wrist camera images from approach runs and split them by route for training and validation.

Validation set · 150 images, 145 objects

| Precision | Recall | mAP50 | mAP50–95 |
|---:|---:|---:|---:|
| 90.6% | 96.6% | **98.3%** | 84.7% |

## VLA training and grasp performance

We recorded 39 demonstrations across six objects, varying their orientation so the gripper could learn to grasp rectangular bricks across their short side. We paired wrist images and joint states with target commands at 30 Hz.

We trained **SmolVLA, TinyVLA and VLA-0-Smol** for 20,000 steps each on the same **57 episodes (26,653 frames)**, including repeated demonstrations at 0°.

![Training loss by model](media/fig_training_loss_20k.png)

White brick · Mean simulated grasp and return time over 3 trials per setting

| Model | Sync | Async | Streaming async |
|---|---:|---:|---:|
| **SmolVLA** | 19.72 s | **19.55 s** | — |
| VLA-0-Smol | 30.97 s | 29.50 s | 24.62 s |
| TinyVLA | Grasp failed | — | — |

### Inference optimization

- **SmolVLA** requested the next prediction with 12 of 50 steps remaining, overlapping inference with arm motion. This saved **0.17 s** over synchronous execution on the white brick.
- **VLA-0-Smol** requested the next prediction with 2 of 8 steps remaining and streamed each complete action. This saved **6.35 s (20.5%)** over synchronous execution in the same test.

#### SmolVLA compute optimizations

Black brick · Mean of 3 trials per setting · Initial 22.2 s compilation excluded

| Async configuration | Compute per chunk | Simulated grasp and return |
|---|---:|---:|
| Baseline | 270 ms | 18.53 s |
| `torch.compile` | 116 ms | 18.27 s |
| **`torch.compile` + TF32** | **109 ms** | **17.89 s** |

#### Additional experiments

| Experiment | Result |
|---|---|
| SmolVLA denoising, 10 → 5 iterations | Compute fell from 270 to 167 ms, but grasp and return time rose from 18.53 to 19.73 s. |
| Visual token pruning | At 90% retention, SmolVLA timed out and VLA-0-Smol returned unsteadily. At 75%, both failed to approach the object. |
| Exact-match visual feature caching | SmolVLA recorded 0/30 hits and VLA-0-Smol recorded 0/80. |
| Reduced precision | SmolVLA paused and reversed during descent with INT8. VLA-0-Smol failed to grasp with FP8 and INT8. |
| VLA-0-Smol speculative decoding | With 3 n-gram draft tokens, wall-clock command wait rose from 8.11 to 16.46 s and simulated grasp and return time rose from 24.62 to 28.67 s. |

#### SmolVLA language decoder precision

Separate experiment · Mean of 3 trials per setting

| Metric | Default | BF16 | FP8 | INT8 |
|---|---:|---:|---:|---:|
| Peak VRAM | 1,856 MiB | 1,760 MiB | 1,746 MiB | 1,726 MiB |
| Simulated grasp and return | 18.37 s | 18.33 s | 17.90 s | 18.73 s |

**Selected configuration** — Async SmolVLA · `torch.compile` + TF32 · 10 denoising iterations · 100% visual tokens · default decoder precision

## License and credits

Original code and configuration · [AGPL-3.0-only](LICENSE) (media excluded)

- [Hiwonder JetRover](https://github.com/Hiwonder/JetRover/tree/3011e4f05d8458ebb14be695aa7362cb86356789/src) · [MIT](src/jetrover_navigation/LICENSE.Hiwonder) · Copyright (c) 2026 Hiwonder
- [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2/tree/11864e4ac6789dc81fd71bad51e43339c01deca2) · [Apache-2.0](src/third_party/frontier_exploration_ros2/LICENSE) · [Modifications](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/config/mapper_params_online_sync.yaml) · [Nav2](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/params/nav2_params.yaml) · [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) · [Ultralytics YOLO](https://www.ultralytics.com/license) · [LeRobot](https://github.com/huggingface/lerobot) · [SmolVLA](https://huggingface.co/lerobot/smolvla_base)
