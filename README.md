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
- **Grasp dataset** — We trained all three policies on the same **33 episodes and 16,213 frames**, one demonstration per scenario.
- **Inference optimization** — With `torch.compile` and TF32, asynchronous SmolVLA reduced inference latency by **58.2%** and averaged **16.987 s** to grasp a white brick and return the arm home.

---

## System Architecture

![System Architecture](media/system_architecture.png)

Once the robot maps the bin, the mission manager selects a requested object. Nav2 drives toward its mapped position, then `velocity_gate` gives the wrist-camera alignment controller exclusive control of the base. SmolVLA handles the grasp. At the bin, the arm follows seven waypoints computed with inverse kinematics to lower and release the object.

### Package Overview

| Package | Role |
|---|---|
| [jetrover_bringup](src/jetrover_bringup/README.md) | Mission state machine, target selection, and exclusive velocity arbitration (`velocity_gate`) |
| [jetrover_navigation](src/jetrover_navigation/README.md) | 2D SLAM, Python bridge to the C++ frontier explorer and Nav2 path following |
| [jetrover_vision](src/jetrover_vision/README.md) | YOLO26n detection, RGB-D 3D landmark projection, and close-range visual alignment |
| [jetrover_manipulation](src/jetrover_manipulation/README.md) | Async SmolVLA inference, HOME detection and gripper hold (`ReturnHold`), and inverse kinematics for placement |
| [frontier_exploration_ros2](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md) | Modified C++ frontier explorer (10 files customized for map handling, preemption, and suppression) |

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

We recorded **12 cube and 21 brick demonstrations** at 30 Hz. For each cube color, we used 0°, ±30° and one 45° orientation (+45° for red and green, −45° for blue). For rectangular bricks, we included both directions at 30°, 45° and 60° alongside 0° so the wrist could align with the short side.

Each frame pairs a wrist image and joint state with six targets in radians — five arm joints and the gripper. We exported the same 33 episodes to LeRobot for SmolVLA and VLA-0-Smol and to HDF5 for TinyVLA.

![Training loss across SmolVLA, TinyVLA, and VLA-0-Smol](media/fig_training_loss_20k.png)

#### Model selection · White brick

Each policy uses a different loss function, so we compared how well the 20K checkpoints picked up the same white brick in Isaac Sim on an RTX 6000 Ada. A trial succeeded if the arm returned home holding the brick within 60 s.

Grasp time runs from the start of the grasp to the arm’s return home on the simulation clock. It excludes exploration and delivery. We report the mean ± sample standard deviation across successful trials. For inference latency, we first took the median request latency within each trial.

| Model | Action generation | Execution | Success | Grasp and return | Peak VRAM |
|---|---|---|---:|---:|---:|
| **SmolVLA** | Flow matching | Async · 50 steps | 100% (10/10) | **17.360 ± 0.397 s** | 1,760 MiB |
| VLA-0-Smol | Autoregressive numeric tokens (0–511) | Streaming async · 8 steps | 100% (10/10) | 21.090 ± 0.549 s | 3,892 MiB |
| TinyVLA | Diffusion | Sync · 10 steps | Approach failed | 60 s timeout | — |

SmolVLA and VLA-0-Smol both succeeded in all ten trials. We selected **SmolVLA** because it finished **3.730 s sooner** on average and used **2,132 MiB less** peak VRAM in these configurations. TinyVLA could not follow the approach trajectory within the time limit.

#### Simulation time by execution mode

| Model | Sync | Async | Streaming async |
|---|---:|---:|---:|
| SmolVLA | 17.860 ± 0.088 s | **17.360 ± 0.397 s** | — |
| VLA-0-Smol | 28.122 ± 0.862 s | 26.202 ± 0.731 s | **21.090 ± 0.549 s** |

All five configurations succeeded in 10/10 trials. Synchronous control waits until the current chunk ends before requesting the next one.

- **SmolVLA** — At 30 Hz, the client requests a new chunk with 12 of 50 steps left. It skips the steps already executed while waiting for the response. This cut average grasp time by 0.500 s.
- **VLA-0-Smol** — Async control requests the next eight steps with two left and waits for the full chunk. Streaming requests them with one left and can use the first complete action as soon as it arrives. With these settings, streaming cut grasp time by **25.0%** versus synchronous control.

#### SmolVLA compute optimization · Async

| Configuration | Success | Inference latency | Grasp and return |
|---|---:|---:|---:|
| Baseline | 100% (10/10) | 274.472 ± 3.074 ms | 17.360 ± 0.397 s |
| 5 denoising steps | 80% (4/5) | 167.199 ± 2.503 ms | 17.925 ± 0.148 s |
| **`torch.compile` + TF32** | **100% (5/5)** | **114.636 ± 3.996 ms** | **16.987 ± 0.384 s** |

- **Denoising** — SmolVLA refines a 50-step action sequence over ten iterations. Halving that count reduced inference latency, but the gripper opened during one return and the successful trials took longer. We kept ten iterations.
- **Compilation and TF32** — With ten iterations, `torch.compile` and TF32 reduced inference latency by **58.2%**. Inference overlaps with arm motion, so the average grasp time fell by **0.373 s (2.1%)**.

#### Decoder precision and GPU memory

| Model | Precision | Success | Peak VRAM | Grasp and return |
|---|---|---:|---:|---:|
| SmolVLA · async | Default | 100% (10/10) | 1,760 MiB | 17.360 ± 0.397 s |
| SmolVLA · async | FP8 | 100% (5/5) | 1,746 MiB | 17.813 ± 0.325 s |
| VLA-0-Smol · streaming async | BF16 | 100% (10/10) | 3,892 MiB | 21.090 ± 0.549 s |
| VLA-0-Smol · streaming async | FP8 | 100% (5/5) | 4,144 MiB | 21.700 ± 0.359 s |

FP8 saved 14 MiB on SmolVLA and increased peak usage by 252 MiB on VLA-0-Smol. Both models moved less steadily and took longer, so we kept SmolVLA’s default precision and BF16 for VLA-0-Smol.

Peak VRAM covers the inference processes, including memory reserved by vLLM with `gpu_memory_utilization=0.05`.

#### Additional experiments

| Experiment | Result |
|---|---|
| Retain 90% of visual tokens | SmolVLA opened the gripper during the return in all three trials. VLA-0-Smol succeeded in 5/5 trials at 21.980 ± 0.166 s, but motion was unstable. We kept all visual tokens. |
| Exact-match visual feature cache | Reusing features required identical inputs. As the wrist camera moved, earlier trials recorded no hits for SmolVLA (0/30) or VLA-0-Smol (0/80). |
| VLA-0-Smol speculative decoding | We used repeated token sequences to propose three tokens for the model to verify together. Inference latency fell to 544.977 ± 5.558 ms, but grasp time rose to 23.060 ± 0.542 s (5/5 successful). We kept standard streaming. |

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
