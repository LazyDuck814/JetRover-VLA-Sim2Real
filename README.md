# JetRover VLA · Sim-to-Real

**English** · [한국어](README.ko.md)

`ROS 2 Jazzy` · `NVIDIA Isaac Sim` · `Nav2` · `SLAM Toolbox` · `YOLO26n` · `SmolVLA` · `PyTorch`

Autonomous mobile manipulation system for JetRover that explores an unmapped indoor room, collects target bricks and cubes into a bin, and returns to its starting point.

The ROS 2 stack handles exploration, navigation, and visual alignment, while **SmolVLA** generates 6-DoF grasp trajectories from wrist RGB imagery, joint feedback, and language instructions.

![JetRover autonomous block collection in Isaac Sim and RViz](media/demo.gif)

---

## Highlights

- **End-to-end autonomous pipeline** — Unified SLAM mapping, frontier exploration, wrist RGB-D alignment, asynchronous SmolVLA grasping, numerical IK bin placement, and home return in NVIDIA Isaac Sim + ROS 2 Jazzy
- **YOLO26n object detection** — **98.3%** mAP50, 84.7% mAP50–95 across seven classes (including bin) at **1.8 ms/image**
- **Orientation-diverse grasp dataset** — **33 episodes (16,213 frames)** covering 33 unique scenarios, used to train and benchmark four lightweight VLA policies
- **Inference optimization** — Asynchronous SmolVLA with `torch.compile` + TF32 cut inference latency by **58.2%**, averaging **16.987 s** per grasp-and-return cycle

---

## System Architecture

![System Architecture](media/system_architecture.png)

Once the bin is registered on the map, the mission manager selects target objects sequentially. Nav2 drives the base to the object vicinity, after which `velocity_gate` hands exclusive velocity control to the wrist-camera alignment controller. SmolVLA executes the grasp, and at the bin the arm follows seven IK-computed waypoints to lower and release the object.

### Package Overview

| Package | Role |
|---|---|
| [jetrover_bringup](src/jetrover_bringup/README.md) | Mission state machine, target selection, and exclusive velocity arbitration (`velocity_gate`) |
| [jetrover_navigation](src/jetrover_navigation/README.md) | 2D SLAM, Python bridge to the C++ frontier explorer, and Nav2 path following |
| [jetrover_vision](src/jetrover_vision/README.md) | YOLO26n 7-class detection, RGB-D 3D landmark projection, and close-range visual alignment |
| [jetrover_manipulation](src/jetrover_manipulation/README.md) | Async SmolVLA inference, HOME detection and gripper hold (`ReturnHold`), and IK placement |
| [frontier_exploration_ros2](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md) | Customized C++ frontier explorer fork (10 files modified for map handling, preemption, and suppression) |

---

## Experiments & Model Optimization

### 1. YOLO26n Object Detection

Added 300 wrist-camera approach frames (6 classes × 5 routes × 10 images), splitting 4 routes per class for training (240 images) and 1 route for validation (60 images), then merged with the existing red cube dataset to form seven classes.

Validation set · 150 images, 145 objects · **1.8 ms/image**

| Scope | Precision | Recall | mAP50 | mAP50–95 |
|---|---:|---:|---:|---:|
| **All 7 classes** | 90.6% | 96.6% | **98.3%** | 84.7% |
| Blue cube (15 objects) | 84.9% | 80.0% | 92.9% | 73.7% |

### 2. Four-Model VLA Comparison (20,000 Steps)

Trained all four policies on **12 cube + 21 brick demonstrations** recorded at 30 Hz (16,213 frames total). Each frame pairs a wrist RGB image, joint state, and object-specific language instruction with six target joint angles in radians (5 arm joints + gripper). The same 33 episodes were exported to LeRobot format for SmolVLA, VLA-0-Smol, and X-VLA, and to HDF5 for TinyVLA.

| Model | Training steps | Batch size | Loss function | Final loss (20K) |
|---|---:|---:|---|---:|
| SmolVLA | 20,000 | 64 | Flow Matching | 0.00086 |
| VLA-0-Smol | 20,000 | 16 | Token Cross-Entropy | 0.00151 |
| TinyVLA | 20,000 | 16 | Diffusion | 0.05420 |
| X-VLA | 20,000 | 16 | Flow Matching (Action MSE) | 0.00004 |

<img src="media/fig_training_loss_20k_2x2.png" width="700" alt="Training loss across SmolVLA, VLA-0-Smol, TinyVLA, and X-VLA">

[X-VLA](https://huggingface.co/lerobot/xvla-base) predicts 30 actions per chunk. Plots use logarithmic y-axes; because training objectives differ, curves are examined for per-model convergence trends.

#### Model selection · White brick

Evaluated inference and execution on an RTX 6000 Ada using a single white brick under fixed initial conditions and seed (`42`). A trial counted as successful if the arm returned home holding the brick within 60 s of simulation time in Isaac Sim.

Grasp time measures simulation time from grasp start to arm return (excluding exploration and delivery) and is reported as mean ± sample standard deviation across successful trials. Inference latency is the mean of the per-trial medians of server-side inference time measured by wall clock.

| Model | Action generation | Execution | Success | Grasp and return | Peak VRAM |
|---|---|---|---:|---:|---:|
| **SmolVLA** | Flow matching | Async · 50 steps · `torch.compile` + TF32 | 100% (5/5) | **16.987 ± 0.384 s** | 1,760 MiB |
| VLA-0-Smol | Autoregressive numeric tokens (0–511) | Streaming async · 8 steps · FP16 | 100% (5/5) | 20.993 ± 0.487 s | 3,636 MiB |
| X-VLA | Flow matching with soft prompts | Async · 30 steps · `torch.compile` + BF16 | 100% (5/5) | 17.713 ± 0.756 s | 2,398 MiB |
| TinyVLA | Diffusion | Sync · 10 steps | Approach failed | 60 s timeout | — |

At 20K, the selected configurations for SmolVLA, VLA-0-Smol, and X-VLA each succeeded in 5/5 trials. Considering onboard memory limits (Jetson Orin NX 16GB alongside YOLO26n), **SmolVLA** was selected for achieving the shortest grasp time, lowest latency, and lowest peak VRAM (**0.726 s** faster and **638 MiB** less VRAM than the selected X-VLA configuration).

TinyVLA timed out during approach at 20K steps. Extending training to 80K reduced training loss from 0.0542 to 0.0237 and improved approach and return trajectories, but insufficient descent depth and inconsistent wrist/gripper timing still caused grasp failures.

#### Grasp time by execution mode

| Model | Sync | Async | Streaming async |
|---|---:|---:|---:|
| SmolVLA | 17.860 ± 0.088 s | **17.360 ± 0.397 s** | — |
| VLA-0-Smol | 28.122 ± 0.862 s | 26.340 ± 0.562 s | **21.427 ± 0.649 s** |
| X-VLA | 18.383 ± 0.088 s | **16.647 ± 0.114 s** | — |

All seven configurations succeeded in 10/10 trials.

- **SmolVLA** — Overlapping chunk inference with arm motion instead of waiting for all 50 steps to drain cut mean grasp time by **0.500 s (2.8%)**
- **VLA-0-Smol** — Streaming emitted the first complete action row before the remaining 8-step chunk finished decoding, cutting mean grasp time by **23.8%** versus synchronous execution
- **X-VLA** — Async execution with 30-step chunks in FP32 reduced mean grasp time by **1.736 s (9.4%)** versus synchronous execution

#### SmolVLA compute optimization · Async

| Configuration | Success | Inference latency | Grasp and return |
|---|---:|---:|---:|
| Baseline | 100% (10/10) | 274.472 ± 3.074 ms | 17.360 ± 0.397 s |
| 5 denoising steps | 80% (4/5) | 167.199 ± 2.503 ms | 17.925 ± 0.148 s |
| **`torch.compile` + TF32** | **100% (5/5)** | **114.636 ± 3.996 ms** | **16.987 ± 0.384 s** |

- **Denoising** — Cutting steps from 10 to 5 lowered latency but caused one premature gripper release during return and slower successful trials → **kept 10 steps**
- **Compilation + TF32** — With 10 denoising steps, `torch.compile` + TF32 reduced inference latency by **58.2%** and mean grasp time by **0.373 s (2.1%)** under overlapped async execution

#### Grasp performance and GPU memory by configuration

| Model | Configuration | Success | Inference latency | Peak VRAM | Grasp and return |
|---|---|---:|---:|---:|---:|
| SmolVLA · async | `torch.compile` + TF32 | 100% (5/5) | 114.636 ± 3.996 ms | 1,760 MiB | 16.987 ± 0.384 s |
| SmolVLA · async | `torch.compile` + Decoder FP16 | 100% (5/5) | 118.435 ± 0.531 ms | 1,900 MiB | 17.413 ± 0.395 s |
| SmolVLA · async | `torch.compile` + Decoder INT8 | 100% (5/5) | 300.470 ± 2.140 ms | 1,730 MiB | 17.427 ± 0.684 s |
| VLA-0-Smol · streaming async | BF16 | 100% (10/10) | 608.802 ± 3.485 ms | 3,892 MiB | 21.427 ± 0.649 s |
| VLA-0-Smol · streaming async | FP16 | 100% (5/5) | 660.613 ± 6.256 ms | 3,636 MiB | 20.993 ± 0.487 s |
| VLA-0-Smol · streaming async | INT8 | 100% (5/5) | 604.323 ± 3.072 ms | 3,814 MiB | 21.067 ± 0.399 s |
| X-VLA · async | FP32 · 10 denoising steps | 100% (10/10) | 232.538 ± 4.002 ms | 4,038 MiB | 16.647 ± 0.114 s |
| X-VLA · async | FP32 · 5 denoising steps | 100% (5/5) | 172.498 ± 2.157 ms | 4,038 MiB | 16.687 ± 0.045 s |
| X-VLA · async | `torch.compile` + TF32 | 100% (5/5) | 174.315 ± 6.942 ms | 4,232 MiB | 16.613 ± 0.185 s |
| X-VLA · async | `torch.compile` + BF16 | 100% (5/5) | 173.070 ± 3.917 ms | 2,398 MiB | 17.713 ± 0.756 s |
| X-VLA · async | `torch.compile` + BF16 + INT8 action transformer weights | 100% (5/5) | 1,393.589 ± 7.332 ms | 2,404 MiB | 18.780 ± 0.602 s |

- **SmolVLA** — All three runs compiled denoising via `torch.compile`. TF32 achieved the lowest grasp time and inference latency; INT8 saved 30 MiB VRAM but raised latency to 300.470 ms
- **VLA-0-Smol** — Selected FP16 as the best candidate for its shortest mean grasp time and 256 MiB lower peak VRAM than BF16, despite higher per-request latency
- **X-VLA** — Halving FP32 denoising from 10 to 5 steps cut latency by ~60 ms with only a 0.040 s grasp-time change. `torch.compile` + TF32 was fastest (16.613 s) but used 4,232 MiB VRAM. To fit onboard memory constraints, `torch.compile` + BF16 (10 steps) was selected as the candidate (cutting peak VRAM by **40.6%** and latency by **25.6%** vs. async FP32, with +1.066 s grasp time due to minor reverse corrections and hesitation). Additional INT8 weight quantization on the action transformer increased latency ~8.05× without reducing VRAM

Peak VRAM reflects the inference processes, including memory pre-allocated by vLLM under `gpu_memory_utilization=0.05`.

#### Additional experiments

| Experiment | Outcome & Decision |
|---|---|
| Retain 90% of visual tokens | SmolVLA failed 0/3 (gripper opened during return). VLA-0-Smol passed 5/5 (21.020 ± 0.330 s), but the gain was negligible within variance → **kept 100% for both** |
| Retain 70% of visual tokens · VLA-0-Smol | 4/5 passed (21.233 ± 0.594 s); wrist rotation varied across trials and one out-of-range action token aborted return → **rejected** |
| Retain 90% or 70% of visual tokens · X-VLA | Kept 45 (90%) or 35 (70%) of 50 wrist tokens; both passed 5/5 (16.567 ± 0.207 s and 16.567 ± 0.033 s), but latencies (232.932 and 234.366 ms) did not beat the 232.538 ms baseline → **kept 100%** |
| VLA-0-Smol speculative decoding | 3-token n-gram drafting cut inference latency to 543.569 ± 5.533 ms, but increased grasp time to 22.247 ± 0.592 s (5/5) → **kept standard streaming** |

#### Exact-match visual feature caching

Configured to reuse cached visual features only on exact wrist-frame matches. Continuous wrist-camera motion prevented any cache hits across all three models.

| Model | Cache hit rate | Grasp and return | Inference latency | Peak VRAM |
|---|---:|---:|---:|---:|
| SmolVLA | 0% | 18.233 ± 0.424 s | 274.189 ± 1.796 ms | 1,772 MiB |
| VLA-0-Smol | 0% | 21.767 s | 612.770 ms | 3,892 MiB |
| X-VLA | 0% | 16.500 s | 240.162 ms | 4,040 MiB |

VLA-0-Smol and X-VLA cache results are single-trial measurements; caching was disabled in all three selected configurations due to zero reuse.

#### Selected configuration

**SmolVLA 20K** · Async (chunk 50) · 10 denoising steps · `torch.compile` + TF32 · default decoder precision · 100% visual tokens · visual feature cache disabled.

- **Success**: 100% (5/5) · **Mean grasp time**: **16.987 ± 0.384 s** · **Inference latency**: **114.636 ± 3.996 ms** · **Peak VRAM**: **1,760 MiB**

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
| [X-VLA](https://github.com/2toinf/X-VLA) | Apache-2.0 | Comparison model ([lerobot/xvla-base](https://huggingface.co/lerobot/xvla-base)) |
| [TinyVLA](https://github.com/liyaxuanliyaxuan/TinyVLA) | MIT | Comparison model |
| [VLA-0](https://github.com/NVlabs/vla0) | [CC BY-NC 4.0](https://github.com/NVlabs/vla0/blob/main/LICENSE) | Reference architecture |
| [vLLM](https://github.com/vllm-project/vllm) | Apache-2.0 | VLA-0-Smol inference server |
| NVIDIA Isaac Sim | NVIDIA License | Virtual indoor environment & evaluation simulator |
