# JetRover VLA · Sim-to-Real

[English](README.md) · **한국어**

JetRover가 사전 지도 없이 실내를 탐색하고 지정한 블록을 하나씩 집어 수거통에 넣습니다. **NVIDIA Isaac Sim**에서 ROS 2 자율주행과 손목 RGB-D 카메라, SmolVLA 집기 제어를 하나의 수거 시스템으로 통합했습니다.

![Isaac Sim과 RViz에서 본 자율 수거 과정](media/demo.gif)

## 자율 수거 과정

1. **탐색과 위치 기록** — LiDAR로 지도를 만들면서 블록과 수거통 위치를 기록합니다. 탐색 중 새로 발견한 블록은 바로 정렬하고, 이미 지도에 기록된 블록은 Nav2로 근처까지 이동한 뒤 정렬합니다.
2. **정렬과 집기** — 탐지 상자의 중심을 기준으로 차체를 회전하고, 손목 카메라 깊이 297 mm를 목표로 감속합니다. SmolVLA는 손목 RGB 영상과 현재 관절각, 언어 지시를 바탕으로 팔과 집게를 제어합니다.
3. **운반과 투입** — 수거통 앞면까지의 거리를 측정하고 역기구학으로 팔 궤적을 계산합니다. 수거통 위에서 집게를 내려 블록을 놓은 뒤 다음 블록을 찾거나 출발점으로 복귀합니다.

### ROS 2 패키지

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

블록 6종과 수거통을 탐지하도록 YOLO26n을 학습했습니다. 접근 거리와 각도가 달라지는 장면을 반영하기 위해 손목 카메라 영상 300장을 추가하고, 주행 경로별로 학습·검증 데이터를 나눴습니다.

검증 데이터 · 이미지 150장, 객체 145개

| 정밀도 | 재현율 | mAP50 | mAP50–95 |
|---:|---:|---:|---:|
| 90.6% | 96.6% | **98.3%** | 84.7% |

## VLA 학습과 집기 성능

직사각형 레고의 짧은 면에 맞춰 손목을 돌릴 수 있도록 물체 6종의 방향을 바꿔 가며 집기 시범 39개를 수집했습니다. 손목 영상과 관절 상태를 목표 관절 명령에 맞춰 30 Hz로 정렬했습니다.

0° 시범을 반복 반영해 **57개 에피소드(26,653프레임)**를 구성하고, 같은 데이터로 **SmolVLA, TinyVLA, VLA-0-Smol**을 각각 20,000스텝 학습했습니다.

![모델별 학습 손실](media/fig_training_loss_20k.png)

흰 레고 집기 및 팔 복귀 시간 · 설정별 시뮬레이션 3회 평균

| 모델 | 동기 | 비동기 | 스트리밍 비동기 |
|---|---:|---:|---:|
| **SmolVLA** | 19.72 s | **19.55 s** | — |
| VLA-0-Smol | 30.97 s | 29.50 s | 24.62 s |
| TinyVLA | 집기 실패 | — | — |

### 추론 최적화

- **SmolVLA** — 50스텝 중 12스텝이 남으면 다음 추론을 요청해 팔 동작과 연산을 겹쳤습니다. 흰 레고 집기와 복귀 시간이 동기식보다 **0.17초** 줄었습니다.
- **VLA-0-Smol** — 8스텝 중 2스텝이 남으면 다음 추론을 요청하고, 한 스텝씩 완성되는 대로 전달했습니다. 같은 실험에서 동기식보다 **6.35초(20.5%)** 단축했습니다.

#### SmolVLA 연산 가속

검은 레고 · 설정별 3회 평균 · 최초 컴파일 22.2초 제외

| 비동기 실행 설정 | 청크당 연산 시간 | 집기 및 복귀 시간(시뮬레이션) |
|---|---:|---:|
| 기본 | 270 ms | 18.53 s |
| `torch.compile` | 116 ms | 18.27 s |
| **`torch.compile` + TF32** | **109 ms** | **17.89 s** |

#### 추가 최적화 실험

| 실험 | 결과 |
|---|---|
| SmolVLA 디노이징 10회 → 5회 | 추론 시간은 270 → 167 ms로 줄었지만 집기 및 복귀 시간은 18.53 → 19.73초로 증가 |
| 시각 토큰 프루닝 | 90% 유지 시 SmolVLA는 시간 초과, VLA-0-Smol은 복귀 불안정. 75%에서는 모두 접근 실패 |
| 시각 특징 완전 일치 캐싱 | 캐시 적중 횟수는 SmolVLA 0/30회, VLA-0-Smol 0/80회 |
| 저정밀도 추론 | SmolVLA INT8에서 하강 중 끊김과 역방향 동작 발생. VLA-0-Smol은 FP8·INT8에서 집기 실패 |
| VLA-0-Smol 추측 디코딩 | n-gram 후보 토큰 3개 적용 시 실제 명령 대기 8.11 → 16.46초, 시뮬레이션 집기 및 복귀 24.62 → 28.67초 |

#### SmolVLA 언어 디코더 정밀도 비교

별도 실험 · 설정별 3회 평균

| 측정 항목 | 기본 정밀도 | BF16 | FP8 | INT8 |
|---|---:|---:|---:|---:|
| 최대 VRAM | 1,856 MiB | 1,760 MiB | 1,746 MiB | 1,726 MiB |
| 집기 및 복귀 시간(시뮬레이션) | 18.37 s | 18.33 s | 17.90 s | 18.73 s |

**최종 채택** — SmolVLA 비동기 추론 · `torch.compile` + TF32 · 디노이징 10회 · 시각 토큰 100% · 디코더 기본 정밀도

## 라이선스와 출처

자체 코드 및 설정 · [AGPL-3.0-only](LICENSE) (영상·그래프 제외)

- [Hiwonder JetRover](https://github.com/Hiwonder/JetRover/tree/3011e4f05d8458ebb14be695aa7362cb86356789/src) · [MIT](src/jetrover_navigation/LICENSE.Hiwonder) · Copyright (c) 2026 Hiwonder
- [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2/tree/11864e4ac6789dc81fd71bad51e43339c01deca2) · [Apache-2.0](src/third_party/frontier_exploration_ros2/LICENSE) · [변경 내역](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/config/mapper_params_online_sync.yaml) · [Nav2](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/params/nav2_params.yaml) · [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) · [Ultralytics YOLO](https://www.ultralytics.com/license) · [LeRobot](https://github.com/huggingface/lerobot) · [SmolVLA](https://huggingface.co/lerobot/smolvla_base)
