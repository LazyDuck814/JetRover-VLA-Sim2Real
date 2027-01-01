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
- **Inference optimization** — With `torch.compile` and TF32, asynchronous SmolVLA reduced inference latency by **58.2%** and averaged **16.987 s** per grasp and return.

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

The **12 cube and 21 brick demonstrations** yielded 16,213 frames at 30 Hz.

Each frame pairs a wrist RGB image, joint state and object-specific language instruction with six target angles in radians for the five arm joints and the gripper. We exported the same 33 episodes to LeRobot for SmolVLA and VLA-0-Smol and to HDF5 for TinyVLA.

| Model | Training steps | Batch size | Loss function | Final loss (20K) |
|---|---:|---:|---|---:|
| SmolVLA | 20,000 | 64 | Flow Matching | 0.00086 |
| VLA-0-Smol | 20,000 | 16 | Token Cross-Entropy | 0.00151 |
| TinyVLA | 20,000 | 16 | Diffusion | 0.05420 |

![Training loss across SmolVLA, TinyVLA, and VLA-0-Smol](media/fig_training_loss_20k.png)

#### Model selection · White brick

To compare inference and execution on an RTX 6000 Ada, we used one white brick, identical starting conditions and a fixed seed (`42`). This comparison excludes generalization across object orientations.

A trial succeeded if the arm returned home holding the brick within 60 s of simulation time in Isaac Sim.

Grasp time runs from the start of the grasp to the arm’s return home on the simulation clock. It excludes exploration and delivery. We report the mean ± sample standard deviation across successful trials. For inference latency, we first took the median server-side inference time per request (wall-clock time) within each trial.

| Model | Action generation | Execution | Success | Grasp and return | Peak VRAM |
|---|---|---|---:|---:|---:|
| **SmolVLA** | Flow matching | Async · 50 steps · `torch.compile` + TF32 | 100% (5/5) | **16.987 ± 0.384 s** | 1,760 MiB |
| VLA-0-Smol | Autoregressive numeric tokens (0–511) | Streaming async · 8 steps · FP16 | 100% (5/5) | 20.993 ± 0.487 s | 3,636 MiB |
| TinyVLA | Diffusion | Sync · 10 steps | Approach failed | 60 s timeout | — |

At 20K steps, SmolVLA and VLA-0-Smol each succeeded in all five trials with the configurations above. We selected **SmolVLA** for the collection system because it finished **4.006 s sooner** on average and used **1,876 MiB less** peak VRAM.

TinyVLA timed out during approach at 20K steps. Further training to 80K reduced training loss from 0.0542 to 0.0237 and improved the approach and return motions. The gripper still stopped too high, wrist rotation and gripper timing were inconsistent, and the grasp failed.

#### Grasp time and command wait by execution mode

| Model | Mode | Grasp and return (simulation time) | Cumulative command wait (wall time) |
|---|---|---:|---:|
| SmolVLA | Sync | 17.860 ± 0.088 s | 4.574 ± 0.026 s |
| SmolVLA | Async | 17.360 ± 0.397 s | 0.489 ± 0.012 s |
| VLA-0-Smol | Sync | 28.122 ± 0.862 s | 49.766 ± 1.871 s |
| VLA-0-Smol | Async | 26.340 ± 0.562 s | 40.565 ± 0.832 s |
| VLA-0-Smol | Streaming async | 21.427 ± 0.649 s | 19.396 ± 0.985 s |

All five configurations succeeded in 10/10 trials. Command wait sums the time the controller spent waiting for actions in each trial.

- **SmolVLA** — Synchronous control finishes all 50 steps before requesting the next chunk. Overlapping inference with motion reduced command wait by **89.3%**.
- **VLA-0-Smol** — Streaming delivers the first complete set of joint and gripper targets while the remaining steps of the eight-step chunk are still being generated. Compared with synchronous control, command wait fell by **61.0%** and simulated grasp time by **23.8%**.

#### SmolVLA compute optimization · Async

| Configuration | Success | Inference latency | Grasp and return |
|---|---:|---:|---:|
| Baseline | 100% (10/10) | 274.472 ± 3.074 ms | 17.360 ± 0.397 s |
| 5 denoising steps | 80% (4/5) | 167.199 ± 2.503 ms | 17.925 ± 0.148 s |
| **`torch.compile` + TF32** | **100% (5/5)** | **114.636 ± 3.996 ms** | **16.987 ± 0.384 s** |

- **Denoising** — SmolVLA refines a 50-step action sequence over ten iterations. Halving that count reduced inference latency, but the gripper opened during one return and the successful trials took longer. We kept ten iterations.
- **Compilation and TF32** — With ten iterations, `torch.compile` and TF32 reduced inference latency by **58.2%**. Inference overlaps with arm motion, so the average grasp time fell by **0.373 s (2.1%)**.

#### Grasp performance and GPU memory by configuration

| Model | Configuration | Success | Inference latency | Peak VRAM | Grasp and return |
|---|---|---:|---:|---:|---:|
| SmolVLA · async | `torch.compile` + TF32 | 100% (5/5) | 114.636 ± 3.996 ms | 1,760 MiB | 16.987 ± 0.384 s |
| SmolVLA · async | `torch.compile` + Decoder FP16 | 100% (5/5) | 118.435 ± 0.531 ms | 1,900 MiB | 17.413 ± 0.395 s |
| SmolVLA · async | `torch.compile` + Decoder INT8 | 100% (5/5) | 300.470 ± 2.140 ms | 1,730 MiB | 17.427 ± 0.684 s |
| VLA-0-Smol · streaming async | BF16 | 100% (10/10) | 608.802 ± 3.485 ms | 3,892 MiB | 21.427 ± 0.649 s |
| VLA-0-Smol · streaming async | FP16 | 100% (5/5) | 660.613 ± 6.256 ms | 3,636 MiB | 20.993 ± 0.487 s |
| VLA-0-Smol · streaming async | INT8 | 100% (5/5) | 604.323 ± 3.072 ms | 3,814 MiB | 21.067 ± 0.399 s |

- **SmolVLA** — All three configurations used `torch.compile` for denoising. TF32 had the shortest mean grasp time and lowest inference latency. The INT8 decoder saved 30 MiB of peak VRAM relative to TF32 but increased inference latency to 300.470 ms.
- **VLA-0-Smol** — We selected FP16 for its shortest mean grasp time and lowest peak VRAM. It used 256 MiB less peak VRAM than BF16, though inference latency was higher.

Peak VRAM covers the inference processes, including memory reserved by vLLM with `gpu_memory_utilization=0.05`.

#### Additional experiments

| Experiment | Result |
|---|---|
| Retain 90% of visual tokens | SmolVLA opened the gripper on the way home in all three trials (0/3). VLA-0-Smol succeeded in all five trials (21.020 ± 0.330 s). |
| Retain 70% of visual tokens · VLA-0-Smol | Four of five trials succeeded (21.233 ± 0.594 s). Wrist rotation varied across trials. An out-of-range action token interrupted one return. |
| VLA-0-Smol speculative decoding | We used repeated token sequences to propose three tokens for the model to verify together. Inference latency fell to 543.569 ± 5.533 ms, but grasp time rose to 22.247 ± 0.592 s (5/5 successful). We kept standard streaming. |

#### Exact-match visual feature caching

We reused visual features only when the wrist-camera input matched exactly. Neither model recorded a cache hit as the camera moved with the arm.

| Model | Cache hits / lookups | Grasp and return | Inference latency | Peak VRAM |
|---|---:|---:|---:|---:|
| SmolVLA | 0/30 | 18.233 ± 0.424 s | 274.189 ± 1.796 ms | 1,772 MiB |
| VLA-0-Smol | 0/84 | 21.767 s | 612.770 ms | 3,892 MiB |

The VLA-0-Smol cache results come from a single grasp trial.

#### Selected configuration

We ran **SmolVLA 20K** asynchronously with 50-step chunks, ten denoising iterations, `torch.compile` and TF32. We kept the default decoder precision and 100% of visual tokens and disabled visual feature caching.

All five grasps succeeded. Grasp and return averaged **16.987 ± 0.384 s**, inference latency averaged **114.636 ± 3.996 ms**, and peak VRAM reached **1,760 MiB**.

---

## Limitations & Future Work

- **Hardware transfer** — Calibrate the camera-to-arm transform and evaluate bin placement on JetRover.
- **Grasp confirmation** — `ReturnHold` detects arm return. We plan to check object retention using vision or servo load.
- **Detection robustness** — Blue cube recall was 80.0%. We plan to collect more blue cube approach images and run more trials under the same conditions.

---

## License & Third-Party Credits

- **Original code & configuration**: [AGPL-3.0-only](LICENSE)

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
