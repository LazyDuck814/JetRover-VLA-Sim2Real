# JetRover VLA · Sim-to-Real

**English** · [한국어](README.ko.md)

`ROS 2 Jazzy` · `NVIDIA Isaac Sim` · `Nav2` · `SLAM Toolbox` · `YOLO26n` · `SmolVLA` · `PyTorch`

JetRover explores an unmapped room, collects the requested bricks and cubes one at a time, deposits them in a bin and returns to its starting point.

The ROS 2 stack handles exploration, navigation and visual alignment. **SmolVLA** generates the grasp motion from a wrist image, joint feedback and a language instruction.

![JetRover autonomous block collection in Isaac Sim and RViz](media/demo.gif)

---

## Highlights

- **End-to-end autonomous pipeline** — We integrated SLAM mapping, frontier exploration, RGB-D visual alignment, asynchronous SmolVLA grasping, numerical IK bin placement and return to the starting point in NVIDIA Isaac Sim with ROS 2 Jazzy.
- **YOLO26n detection** — The detector reached **98.3%** mAP50 and 84.7% mAP50–95 across seven classes, including the bin.
- **Grasp dataset** — 39 demonstrations at varying orientations yielded **57 episodes and 26,653 frames** for all three policies.
- **Inference optimization** — Asynchronous SmolVLA with `torch.compile` and TF32 averaged **17.89 s** to grasp a black brick and return the arm home across three simulation runs.

---

## System Architecture

```mermaid
flowchart LR
    subgraph Sensors["1. Sensors"]
        L["2D LiDAR"]
        C["Wrist RGB-D Camera"]
        J["Odometry"]
        Q["Five arm joints and gripper position"]
    end

    subgraph ROS2["2. ROS 2 Control Stack"]
        N["Navigation<br/>SLAM Toolbox · Frontier · Nav2"]
        V["Vision & Alignment<br/>YOLO26n · 3D Landmarks · Servoing"]
        M["Manipulation<br/>Async SmolVLA · ReturnHold · IK Drop"]
        B["Mission Manager & Velocity Gate<br/>Stage Control · Exclusive cmd_vel"]
    end

    subgraph Actuators["3. Actuators"]
        W["Mecanum Mobile Base"]
        A["5-DOF Arm & Gripper"]
    end

    L --> N
    C --> V
    C --> M
    J --> N & V
    Q --> M
    N & V --> B
    B -->|"Exclusive velocity"| W
    B -.->|"Grasp and placement requests"| M
    M --> A
```

### Package Overview

| Package | Role |
|---|---|
| [jetrover_bringup](src/jetrover_bringup/README.md) | Mission state machine, target selection, and exclusive velocity arbitration (`velocity_gate`) |
| [jetrover_navigation](src/jetrover_navigation/README.md) | 2D SLAM, Python bridge to the C++ frontier explorer and Nav2 path following |
| [jetrover_vision](src/jetrover_vision/README.md) | YOLO26n detection, RGB-D 3D landmark projection, and close-range visual alignment |
| [jetrover_manipulation](src/jetrover_manipulation/README.md) | Async SmolVLA inference, HOME detection and gripper hold (`ReturnHold`), and inverse kinematics for placement |
| [frontier_exploration_ros2](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md) | Modified C++ frontier explorer (10 files customized for map handling, preemption, and suppression) |

---

## Key Engineering Decisions & Problem Solving

1. **Exclusive Base Velocity Arbitration (`velocity_gate`)**
   - *Problem* — Nav2 and close-range visual servoing both control base velocity, risking conflicting commands during mode transitions.
   - *Solution* — `velocity_gate` forwards only the selected input, clears stale commands on handoff and publishes zero velocity during arm motion or on timeout.
2. **Separate Criteria for Landmark Mapping vs. Approach Entry**
   - *Problem* — Triggering close-range approach on noisy detections near the image border repeatedly pulled the rover off its exploration path.
   - *Solution* — We separated mapping from approach entry. With valid depth and TF, the system records a landmark once the full box is at least 1 px inside the frame. It starts alignment only when the left, right and top margins reach 10% for blocks or 3% for the bin.
3. **Wrist Descent and Approach Control**
   - *Problem* — Lowering the wrist camera abruptly at close range shifted the viewpoint and caused depth-latency overshoot past the grasp distance.
   - *Solution* — The wrist lowers progressively from 1.0 to 0.75 m. On a 640 px image, the alignment tolerance narrows from about ±29 px to ±5 px. The base slows toward a wrist camera depth target of **297 mm**.
4. **Rotation-Aware Short-Side Grasping Dataset**
   - *Problem* — Gripping across the short side of a rectangular brick requires a different gripper angle as the brick rotates.
   - *Solution* — We recorded six orientations for each of three cube types and seven for each of three brick types. Each demonstration aligned wrist roll (`joint5`) with the object’s yaw.
5. **Bin Occlusion Recovery & Numerical IK Placement**
   - *Problem* — The bin can leave the wrist camera’s field of view before the base reaches the 250 mm front-wall target.
   - *Solution* — We estimated the remaining travel from the last front-wall measurement and odometry. We then used numerical Jacobian IK (`fit_bin_reach`) to compute a 7-waypoint vertical descent 52 mm inside the bin wall before release.

---

## Experiments & Model Optimization

### 1. YOLO26n Object Detection

We added 300 wrist images from six classes, five routes per class and ten images per route. Four routes per class went to training and one to validation (240 and 60 images). We then merged the existing red cube dataset to cover seven classes.

Validation set · 150 images, 145 objects · **1.8 ms/image**

| Scope | Precision | Recall | mAP50 | mAP50–95 |
|---|---:|---:|---:|---:|
| **All 7 classes** | 90.6% | 96.6% | **98.3%** | 84.7% |
| Blue cube (15 objects) | 84.9% | 80.0% | 92.9% | 73.7% |

### 2. Three-Model VLA Comparison (20,000 Steps)

At each 30 Hz tick we paired the latest available image and joint state with the target command. Each of the six 0° demonstrations appears four times and the other 33 appear once. We exported the same 57 episodes to LeRobot for SmolVLA and VLA-0-Smol and to HDF5 for TinyVLA.

![Training loss across SmolVLA, TinyVLA, and VLA-0-Smol](media/fig_training_loss_20k.png)

#### Model selection · White brick

| Model | Action generation | Execution | Grasp and return |
|---|---|---|---:|
| **SmolVLA** | Flow matching | Async · 50 steps | **19.55 s** (2 runs) |
| VLA-0-Smol | Autoregressive numeric tokens (0–511) | Streaming async · 8 steps | 24.62 s (3 runs) |
| TinyVLA | Diffusion | Sync | Grasp failed at 10k and 20k |

We selected **SmolVLA** based on mean simulation time for grasping and returning the arm home, excluding exploration and delivery. At 30 Hz the client requests a new chunk with 12 of 50 steps remaining. It skips the steps already executed during inference.

#### SmolVLA compute optimization · Black brick

| Async configuration | Median inference | Grasp and return | Runs |
|---|---:|---:|---:|
| Baseline | 270 ms | 18.53 s | 1 |
| `torch.compile` | 116 ms | 18.27 s | 1 |
| **`torch.compile` + TF32** | **109 ms** | **17.89 s** | 3 |

The 109 ms median covers three warm requests and excludes the initial 22.2 s compilation.

<details>
<summary><strong>Execution modes, decoder precision and additional experiments</strong></summary>

#### White brick · Simulation time by execution mode (run counts in parentheses)

| Model | Sync | Async | Streaming Async |
|---|---:|---:|---:|
| **SmolVLA (50)** | 19.72 s (3) | **19.55 s (2)** | — |
| VLA-0-Smol (8) | 30.97 s (1) | 29.50 s (4) | **24.62 s (3)** |
| TinyVLA | Grasp failed | — | — |

#### Decoder precision and GPU memory · Black brick, one run per setting

| Model and runtime | Decoder | Peak observed VRAM | Grasp and return |
|---|---|---:|---:|
| SmolVLA · `torch.compile` + TF32 | Default | 1,856 MiB | 18.37 s |
| SmolVLA | BF16 | 1,760 MiB | 18.33 s |
| SmolVLA | FP8 | 1,746 MiB | 17.90 s |
| SmolVLA | INT8 | 1,726 MiB | 18.73 s |
| VLA-0-Smol · vLLM | BF16 | 23,284 MiB | 22.70 s |

All SmolVLA runs used `torch.compile` and TF32. Only decoder precision varied. Process-level VRAM measurements may include memory reserved by the serving engine.

#### Additional experiments and decisions

| Experiment | Finding & Decision |
|---|---|
| Denoising, 10 → 5 iterations | Median inference fell from 270 to 167 ms, but grasp and return time rose from 18.53 to 19.73 s. We kept 10 iterations. |
| Visual token pruning (90% / 75%) | At 90%, SmolVLA timed out (60 s) and VLA-0-Smol returned unsteadily. At 75%, both models failed to approach. We **kept 100% of the visual tokens**. |
| Exact-match visual feature cache | The cache recorded no hits across 30 SmolVLA and 80 VLA-0-Smol lookups on wrist images. |
| Low-bit quantization | SmolVLA paused and reversed during descent with INT8. VLA-0-Smol failed to grasp with FP8 and INT8. We **kept the default precision**. |
| VLA-0-Smol speculative decoding | A single black brick run with three n-gram draft tokens recorded 16.46 s of wall-clock command wait and 28.67 s of simulated grasp and return time. |

</details>

---

## Limitations & Future Work

- **Hardware transfer** — Calibrate the camera-to-arm transform and evaluate bin placement on JetRover.
- **Grasp confirmation** — `ReturnHold` detects arm return. We plan to check object retention using vision or servo load.
- **Detection robustness** — Blue cube recall is currently 80.0%. We plan to collect more images from different approach angles and increase the number of full-mission trials.

---

## License & Third-Party Credits

- **Original code & configuration**: [AGPL-3.0-only](LICENSE)
- **Media assets (`media/`)**: All Rights Reserved (excluded from AGPL-3.0)

| Project | License | Usage / Notes |
|---|---|---|
| [Hiwonder JetRover](https://github.com/Hiwonder/JetRover/tree/3011e4f05d8458ebb14be695aa7362cb86356789/src) | [MIT](src/jetrover_navigation/LICENSE.Hiwonder) | Navigation / LiDAR filter reference (`jetrover_navigation`) |
| [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2/tree/11864e4ac6789dc81fd71bad51e43339c01deca2) | [Apache-2.0](src/third_party/frontier_exploration_ros2/LICENSE) | Bundled & customized C++ fork ([JETROVER_CHANGES.md](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md)) |
| [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) | [LGPL](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/package.xml) | External ROS 2 online 2D SLAM |
| [Nav2](https://github.com/ros-navigation/navigation2) | Apache-2.0 | External ROS 2 navigation stack |
| [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) | [BSD](https://github.com/robo-friends/m-explore-ros2/blob/main/explore/package.xml) | Frontier exploration reference |
| [Ultralytics YOLO](https://www.ultralytics.com/license) | AGPL-3.0 / Commercial | External dependency for YOLO26n detection |
| [LeRobot](https://github.com/huggingface/lerobot) · [SmolVLA](https://huggingface.co/lerobot/smolvla_base) | Apache-2.0 | VLA training & inference framework / base model |
| [TinyVLA](https://github.com/liyaxuanliyaxuan/TinyVLA) | MIT | Comparison model |
| [VLA-0](https://github.com/NVlabs/vla0) | [CC BY-NC 4.0](https://github.com/NVlabs/vla0/blob/main/LICENSE) | Reference architecture |
| [vLLM](https://github.com/vllm-project/vllm) | Apache-2.0 | VLA-0-Smol inference server |
| NVIDIA Isaac Sim | NVIDIA License | Virtual indoor environment & evaluation simulator |
