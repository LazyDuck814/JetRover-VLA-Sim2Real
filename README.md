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

We selected **SmolVLA** for the shortest mean grasp and return time. The controller requests the next 50-step action chunk with 12 steps remaining, so the arm keeps moving during inference.

- **SmolVLA** · With `torch.compile` and TF32, mean grasp and return time fell from **18.53 s to 17.89 s** in a separate black brick test (3 trials per setting).
- **VLA-0-Smol** · Streaming each action as soon as it was complete reduced mean time by **20.5%** compared with synchronous execution on the white brick.

## License and credits

Original code and configuration · [AGPL-3.0-only](LICENSE) (media excluded)

- [Hiwonder JetRover](https://github.com/Hiwonder/JetRover/tree/3011e4f05d8458ebb14be695aa7362cb86356789/src) · [MIT](src/jetrover_navigation/LICENSE.Hiwonder) · Copyright (c) 2026 Hiwonder
- [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2/tree/11864e4ac6789dc81fd71bad51e43339c01deca2) · [Apache-2.0](src/third_party/frontier_exploration_ros2/LICENSE) · [Modifications](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/config/mapper_params_online_sync.yaml) · [Nav2](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/params/nav2_params.yaml) · [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) · [Ultralytics YOLO](https://www.ultralytics.com/license) · [LeRobot](https://github.com/huggingface/lerobot) · [SmolVLA](https://huggingface.co/lerobot/smolvla_base)
