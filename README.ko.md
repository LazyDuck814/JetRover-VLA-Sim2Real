# JetRover VLA · Sim-to-Real

[English](README.md) · **한국어**

`ROS 2 Jazzy` · `NVIDIA Isaac Sim` · `Nav2` · `SLAM Toolbox` · `YOLO26n` · `SmolVLA` · `PyTorch`

JetRover가 사전 지도 없이 실내를 탐색하고, 지정한 레고와 큐브를 하나씩 수거통에 넣은 뒤 출발점으로 복귀합니다.

ROS 2에서 탐색과 주행, 카메라 기반 정렬을 처리하고 **SmolVLA**가 손목 영상과 관절 상태, 언어 지시를 바탕으로 집기 동작을 생성합니다.

![Isaac Sim과 RViz에서 본 자율 수거 과정](media/demo.gif)

---

## 핵심 성과 요약

- **전 과정 자율 정리 통합 구현** — NVIDIA Isaac Sim과 ROS 2 Jazzy에서 SLAM 지도 생성, 프론티어 탐색, 손목 RGB-D 정밀 정렬, 비동기 SmolVLA 집기, 역기구학 기반 수거통 투입, 출발점 복귀를 하나의 과정으로 통합했습니다.
- **YOLO26n 객체 탐지** — 수거통 포함 7개 클래스에서 mAP50 **98.3%**, mAP50–95 84.7%를 기록했습니다.
- **회전각별 집기 데이터** — 시범 39개에서 **57개 에피소드와 26,653프레임**을 구성해 세 모델에 공통으로 사용했습니다.
- **추론 최적화** — 비동기 SmolVLA에 `torch.compile`과 TF32를 적용해 검은 레고 집기와 팔 복귀에 평균 **17.89초**가 걸렸습니다.

---

## 시스템 아키텍처

![시스템 아키텍처](media/system_architecture_ko.png)

### 패키지 구성

| 패키지 | 담당 역할 |
|---|---|
| [jetrover_bringup](src/jetrover_bringup/README.md) | 전체 수거 상태 머신, 대상 선택 및 배타적 속도 전환(`velocity_gate`) |
| [jetrover_navigation](src/jetrover_navigation/README.md) | 2D SLAM, Python 브리지로 C++ 프론티어 탐색기 제어, Nav2 경로 추종 |
| [jetrover_vision](src/jetrover_vision/README.md) | YOLO26n 7종 탐지, RGB-D 3D 지도 좌표 등록 및 근거리 시각 정렬 |
| [jetrover_manipulation](src/jetrover_manipulation/README.md) | SmolVLA 비동기 추론, HOME 복귀 감지와 집게 유지(`ReturnHold`), 역기구학 기반 투입 |
| [frontier_exploration_ros2](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md) | C++ 프론티어 탐색기 커스텀 포크 (맵 처리·선점·억제 관련 10개 파일 수정) |

---

## 모델 비교 및 추론 최적화

### 1. YOLO26n 객체 탐지

손목 카메라로 접근 장면 300장(6종 × 5개 경로 × 10장)을 추가 수집했습니다. 클래스별로 4개 경로는 학습에, 1개 경로는 검증에 배정해 총 240장과 60장으로 나눴습니다. 기존 빨간 큐브 데이터와 합쳐 7개 클래스를 구성했습니다.

검증셋 · 이미지 150장, 객체 145개 · 추론 **1.8 ms/장**

| 대상 | 정밀도 | 재현율 | mAP50 | mAP50–95 |
|---|---:|---:|---:|---:|
| **전체 7종** | 90.6% | 96.6% | **98.3%** | 84.7% |
| 파란 큐브 (15개) | 84.9% | 80.0% | 92.9% | 73.7% |

### 2. 경량 VLA 3종 비교 (20,000스텝)

30 Hz 기준으로 각 시각까지 수신한 최신 영상·관절 상태와 목표 관절 명령을 연결했습니다. 0° 시범 6개를 각각 4회, 나머지 33개를 1회씩 반영했습니다. 같은 57개 에피소드를 SmolVLA와 VLA-0-Smol에는 LeRobot 형식으로, TinyVLA에는 HDF5 형식으로 제공했습니다.

![SmolVLA, TinyVLA, VLA-0-Smol 20,000스텝 학습 손실](media/fig_training_loss_20k.png)

#### 모델 선택 · 흰 레고

| 모델 | 행동 생성 방식 | 실행 방식 | 집기·복귀 시간 |
|---|---|---|---:|
| **SmolVLA** | Flow Matching | 비동기 · 50스텝 | **19.55초** |
| VLA-0-Smol | 숫자 토큰 순차 생성(0–511) | 스트리밍 비동기 · 8스텝 | 24.62초 |
| TinyVLA | Diffusion | 동기 | 집기 실패 (10K·20K) |

탐색과 운반을 제외한 시뮬레이션 시간으로 비교해 **SmolVLA**를 선택했습니다. 30 Hz로 제어하면서 50스텝 중 12스텝이 남으면 다음 청크를 요청하고, 추론 중 실행한 스텝만큼 새 청크 앞부분을 건너뜁니다.

#### SmolVLA 연산 최적화 · 검은 레고

| 비동기 설정 | 추론 중앙값 | 집기·복귀 시간 |
|---|---:|---:|
| 기본 | 270 ms | 18.53초 |
| `torch.compile` | 116 ms | 18.27초 |
| **`torch.compile` + TF32** | **109 ms** | **17.89초** |

최초 컴파일 22.2초는 제외했습니다. 109 ms는 워밍업 후 추론 시간의 중앙값입니다.

<details>
<summary><strong>실행 방식, 디코더 정밀도 및 추가 최적화 실험</strong></summary>

#### 흰 레고 · 실행 방식별 시뮬레이션 시간

| 모델 | 동기식 | 비동기식 | 스트리밍 비동기식 |
|---|---:|---:|---:|
| **SmolVLA (50)** | 19.72초 | **19.55초** | — |
| VLA-0-Smol (8) | 30.97초 | 29.50초 | **24.62초** |
| TinyVLA | 집기 실패 | — | — |

#### 언어 디코더 정밀도와 GPU 메모리 · 검은 레고

| 모델 및 실행 환경 | 디코더 | 최대 관측 VRAM | 집기·복귀 시간 |
|---|---|---:|---:|
| SmolVLA · `torch.compile` + TF32 | 기본 | 1,856 MiB | 18.37초 |
| SmolVLA | BF16 | 1,760 MiB | 18.33초 |
| SmolVLA | FP8 | 1,746 MiB | 17.90초 |
| SmolVLA | INT8 | 1,726 MiB | 18.73초 |
| VLA-0-Smol · vLLM | BF16 | 23,284 MiB | 22.70초 |

SmolVLA는 `torch.compile`과 TF32를 고정하고 디코더 정밀도만 바꿨습니다. VRAM은 추론 서버의 예약 메모리를 포함할 수 있는 프로세스 기준 측정값입니다.

#### 추가 실험과 선택 근거

| 실험 | 결과 및 판단 |
|---|---|
| 디노이징 10회 → 5회 | 추론 중앙값은 270 → 167 ms로 줄었지만 집기·복귀 시간은 18.53 → 19.73초로 늘어 10회를 유지했습니다. |
| 시각 토큰 프루닝 (90% / 75%) | 90%에서는 SmolVLA가 제한 시간(60초)을 초과했고 VLA-0의 복귀가 불안정했습니다. 75%에서는 두 모델 모두 접근에 실패해 **시각 토큰을 100% 유지**했습니다. |
| 시각 특징 완전 일치 캐싱 | 손목 영상의 캐시 적중 횟수는 SmolVLA가 0/30회, VLA-0-Smol이 0/80회였습니다. |
| 저정밀도 양자화 | SmolVLA는 INT8에서 하강 중 동작이 끊기거나 반대로 움직였고, VLA-0는 FP8과 INT8에서 집기에 실패했습니다. 이에 따라 **기본 정밀도를 유지**했습니다. |
| VLA-0-Smol 추측 디코딩 | n-gram 후보 3개를 적용한 검은 레고 실험에서 실제 명령 대기 16.46초, 시뮬레이션 집기·복귀 28.67초를 기록했습니다. |

</details>

---

## 한계 및 향후 계획

- **실물 이식** — 카메라와 팔의 좌표계를 보정하고 수거통 투입 궤적을 실물 JetRover에서 검증합니다.
- **파지 판정** — `ReturnHold`는 팔의 복귀를 감지합니다. 물체가 집게에 남아 있는지는 영상이나 서보 부하로 별도 판정할 계획입니다.
- **취약 클래스 보강** — 재현율이 상대적으로 낮은 파란 큐브(80.0%)의 접근 데이터를 보강하고 동일한 조건에서 반복 측정 횟수를 늘릴 계획입니다.

---

## 라이선스 및 출처

- **자체 코드 및 설정**: [AGPL-3.0-only](LICENSE)
- **미디어 자산 (`media/`)**: All Rights Reserved (AGPL-3.0 적용 제외)

| 프로젝트 | 라이선스 | 사용 범위 / 비고 |
|---|---|---|
| [Hiwonder JetRover](https://github.com/Hiwonder/JetRover/tree/3011e4f05d8458ebb14be695aa7362cb86356789/src) | [MIT](src/jetrover_navigation/LICENSE.Hiwonder) | 내비게이션 · LiDAR 필터 참고 (`jetrover_navigation`) |
| [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2/tree/11864e4ac6789dc81fd71bad51e43339c01deca2) | [Apache-2.0](src/third_party/frontier_exploration_ros2/LICENSE) | C++ 프론티어 탐색기 커스텀 포크 ([변경 내역](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md)) |
| [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) | [LGPL](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/package.xml) | 외부 ROS 2 실시간 2D SLAM |
| [Nav2](https://github.com/ros-navigation/navigation2) | Apache-2.0 | 외부 ROS 2 자율주행 스택 |
| [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) | [BSD](https://github.com/robo-friends/m-explore-ros2/blob/main/explore/package.xml) | 프론티어 탐색 구조 참고 |
| [Ultralytics YOLO](https://www.ultralytics.com/license) | AGPL-3.0 / Commercial | YOLO26n 탐지 외부 의존성 |
| [LeRobot](https://github.com/huggingface/lerobot) · [SmolVLA](https://huggingface.co/lerobot/smolvla_base) | Apache-2.0 | VLA 학습·추론 프레임워크 및 베이스 모델 |
| [TinyVLA](https://github.com/liyaxuanliyaxuan/TinyVLA) | MIT | 비교 모델 |
| [VLA-0](https://github.com/NVlabs/vla0) | [CC BY-NC 4.0](https://github.com/NVlabs/vla0/blob/main/LICENSE) | 참고 모델 구조 |
| [vLLM](https://github.com/vllm-project/vllm) | Apache-2.0 | VLA-0-Smol 추론 서버 |
| NVIDIA Isaac Sim | NVIDIA License | 가상 실내 환경 구축 및 통합 검증 시뮬레이터 |
