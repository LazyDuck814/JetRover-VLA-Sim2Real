# JetRover VLA · Sim-to-Real

[English](README.md) · **한국어**

NVIDIA Isaac Sim에서 사전 지도 없이 실내를 탐색하고, SmolVLA로 지정한 블록을 집어 수거통에 넣는 ROS 2 로봇을 구현했습니다.

![Isaac Sim과 RViz에서 본 자율 수거 과정](media/demo.gif)

## ROS 2 패키지

| 패키지 | 구현 기능 |
|---|---|
| [bringup](src/jetrover_bringup/README.md) | 수거 대상 선택과 임무 제어 |
| [navigation](src/jetrover_navigation/README.md) | LiDAR SLAM, 프론티어 탐색, Nav2 주행 |
| [vision](src/jetrover_vision/README.md) | YOLO26n 탐지, 지도 등록, RGB-D 근거리 정렬 |
| [manipulation](src/jetrover_manipulation/README.md) | SmolVLA 비동기 집기와 역기구학 기반 수거통 투입 |

<details>
<summary>시스템 흐름도</summary>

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

## YOLO26n 객체 탐지

블록 6종과 수거통 · 검증 이미지 150장 · 객체 145개

| 정밀도 | 재현율 | mAP50 | mAP50–95 |
|---:|---:|---:|---:|
| 90.6% | 96.6% | **98.3%** | 84.7% |

## VLA 학습과 집기 성능

시범 39개 · 에피소드 57개 · 26,653프레임 · 모델별 20,000스텝 학습

![모델별 학습 손실](media/fig_training_loss_20k.png)

흰 레고 집기 및 팔 복귀 시간 · 설정별 시뮬레이션 3회 평균

| 모델 | 동기 | 비동기 | 스트리밍 비동기 |
|---|---:|---:|---:|
| **SmolVLA** | 19.72 s | **19.55 s** | — |
| VLA-0-Smol | 30.97 s | 29.50 s | 24.62 s |
| TinyVLA | 집기 실패 | — | — |

**SmolVLA 비동기 추론**에 `torch.compile`과 TF32를 적용해 검은 레고 집기 및 복귀 시간을 **18.53초에서 17.89초로 단축**했습니다(설정별 3회 평균).

## 라이선스와 출처

자체 코드 및 설정 · [AGPL-3.0-only](LICENSE) (영상·그래프 제외)

- [Hiwonder JetRover](https://github.com/Hiwonder/JetRover/tree/3011e4f05d8458ebb14be695aa7362cb86356789/src) · [MIT](src/jetrover_navigation/LICENSE.Hiwonder) · Copyright (c) 2026 Hiwonder
- [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2/tree/11864e4ac6789dc81fd71bad51e43339c01deca2) · [Apache-2.0](src/third_party/frontier_exploration_ros2/LICENSE) · [변경 내역](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/config/mapper_params_online_sync.yaml) · [Nav2](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/params/nav2_params.yaml) · [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) · [Ultralytics YOLO](https://www.ultralytics.com/license) · [LeRobot](https://github.com/huggingface/lerobot) · [SmolVLA](https://huggingface.co/lerobot/smolvla_base)
