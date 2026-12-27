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
- **회전각별 집기 데이터** — 33개 시나리오를 한 번씩 기록해 **33개 에피소드와 16,213프레임**으로 세 모델을 학습했습니다.
- **추론 최적화** — 비동기 SmolVLA에 `torch.compile`과 TF32를 적용해 추론 지연시간을 **58.2%** 줄였습니다. 흰 레고를 집고 팔이 복귀하기까지 평균 **16.987초**가 걸렸습니다.

---

## 시스템 아키텍처

![시스템 아키텍처](media/system_architecture_ko.png)

수거통 위치를 지도에 등록하면 미션 관리자가 수거할 물체를 선택합니다. Nav2가 물체 근처까지 주행한 뒤에는 `velocity_gate`가 손목 카메라 기반 정렬 제어기의 속도 명령만 차체에 전달합니다. 정렬이 끝나면 SmolVLA가 물체를 집고, 수거통에 도착하면 팔이 역기구학으로 계산한 7개 경유점을 따라 내려가 물체를 놓습니다.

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

30 Hz로 **큐브 시범 12개와 레고 시범 21개**를 기록했습니다. 큐브는 색상마다 0°와 ±30°를 기록하고, 빨간색과 초록색은 +45°, 파란색은 −45°를 추가했습니다. 직사각형 레고는 짧은 면에 맞춰 손목을 양방향으로 돌리도록 색상별로 0°, ±30°, ±45°, ±60°를 기록했습니다.

각 프레임에는 손목 영상과 현재 관절 상태에 대응하는 팔 관절 5축과 집게의 목표 각도 6개를 라디안으로 저장했습니다. 같은 33개 에피소드를 SmolVLA와 VLA-0-Smol에는 LeRobot 형식으로, TinyVLA에는 HDF5 형식으로 제공했습니다.

![SmolVLA, TinyVLA, VLA-0-Smol 20,000스텝 학습 손실](media/fig_training_loss_20k.png)

#### 모델 선택 · 흰 레고

세 모델의 손실 함수가 달라 학습 곡선에서는 모델별 수렴 추이를 확인하고, 성능은 같은 흰 레고를 집는 과제로 비교했습니다. RTX 6000 Ada에서 각 모델의 20,000스텝 체크포인트를 실행해 60초 안에 레고를 잡은 채 팔이 HOME으로 돌아오면 성공으로 기록했습니다.

집기 시간은 탐색과 운반을 제외하고 집기 시작부터 팔이 복귀할 때까지 Isaac Sim에서 흐른 시간입니다. 성공한 시행의 평균 ± 표본 표준편차를 표시했으며, 추론 지연시간은 각 시행에서 요청별 지연시간의 중앙값을 구한 뒤 집계했습니다.

| 모델 | 행동 생성 방식 | 실행 방식 | 성공률 | 집기 및 복귀 시간 | 최대 VRAM |
|---|---|---|---:|---:|---:|
| **SmolVLA** | 플로우 매칭 | 비동기 · 50스텝 | 100% (10/10) | **17.360 ± 0.397초** | 1,760 MiB |
| VLA-0-Smol | 숫자 토큰(0–511) 자기회귀 생성 | 스트리밍 비동기 · 8스텝 | 100% (10/10) | 21.090 ± 0.549초 | 3,892 MiB |
| TinyVLA | 디퓨전 | 동기 · 10스텝 | 접근 실패 | 60초 초과 | — |

SmolVLA와 VLA-0-Smol은 모두 10회 연속 성공했습니다. 두 설정을 비교했을 때 평균 집기 시간이 **3.730초** 짧고 최대 VRAM 사용량이 **2,132 MiB** 적은 **SmolVLA**를 채택했습니다. TinyVLA는 접근 단계에서 목표 궤적을 따라가지 못해 제한 시간을 넘겼습니다.

#### 실행 방식별 시뮬레이션 시간

| 모델 | 동기 | 비동기 | 스트리밍 비동기 |
|---|---:|---:|---:|
| SmolVLA | 17.860 ± 0.088초 | **17.360 ± 0.397초** | — |
| VLA-0-Smol | 28.122 ± 0.862초 | 26.202 ± 0.731초 | **21.090 ± 0.549초** |

다섯 설정 모두 10회씩 성공했습니다. 동기 방식은 현재 청크의 명령을 모두 실행한 뒤 다음 청크를 요청합니다.

- **SmolVLA** — 비동기 방식은 30 Hz에서 50스텝 중 12스텝이 남으면 다음 청크를 요청합니다. 응답을 기다리는 동안 실행한 스텝 수만큼 새 청크의 앞부분을 건너뜁니다. 동기 대비 평균 집기 시간이 0.500초 줄었습니다.
- **VLA-0-Smol** — 비동기 방식은 2스텝이 남으면 다음 청크를 요청해 8스텝을 한꺼번에 받습니다. 스트리밍은 1스텝이 남을 때 요청하고, 첫 스텝의 관절과 집게 목표값이 완성되는 즉시 사용할 수 있습니다. 이 설정에서 동기 대비 평균 집기 시간이 **25.0%** 줄었습니다.

#### SmolVLA 연산 최적화 · 비동기

| 설정 | 성공률 | 추론 지연시간 | 집기 및 복귀 시간 |
|---|---:|---:|---:|
| 기본 설정 | 100% (10/10) | 274.472 ± 3.074 ms | 17.360 ± 0.397초 |
| 디노이징 5회 | 80% (4/5) | 167.199 ± 2.503 ms | 17.925 ± 0.148초 |
| **`torch.compile` + TF32** | **100% (5/5)** | **114.636 ± 3.996 ms** | **16.987 ± 0.384초** |

- **디노이징** — SmolVLA는 50스텝의 동작을 한꺼번에 생성하고 10번에 걸쳐 다듬습니다. 5번으로 줄이면 추론은 빨라졌지만 복귀 중 집게가 한 번 열렸고, 성공한 시행도 평균 집기 시간이 길어져 10회를 유지했습니다.
- **컴파일과 TF32** — 디노이징 10회를 유지하고 `torch.compile`과 TF32를 함께 적용해 추론 지연시간을 **58.2%** 줄였습니다. 비동기 실행에서는 팔이 움직이는 동안 다음 동작을 계산하므로 평균 집기 시간은 **0.373초(2.1%)** 줄었습니다.

#### 디코더 정밀도와 GPU 메모리

| 모델 | 정밀도 | 성공률 | 최대 VRAM | 집기 및 복귀 시간 |
|---|---|---:|---:|---:|
| SmolVLA · 비동기 | 기본 | 100% (10/10) | 1,760 MiB | 17.360 ± 0.397초 |
| SmolVLA · 비동기 | FP8 | 100% (5/5) | 1,746 MiB | 17.813 ± 0.325초 |
| VLA-0-Smol · 스트리밍 비동기 | BF16 | 100% (10/10) | 3,892 MiB | 21.090 ± 0.549초 |
| VLA-0-Smol · 스트리밍 비동기 | FP8 | 100% (5/5) | 4,144 MiB | 21.700 ± 0.359초 |

FP8을 적용하자 최대 VRAM 사용량이 SmolVLA에서는 14 MiB 줄었고 VLA-0-Smol에서는 252 MiB 늘었습니다. 두 모델 모두 동작이 불안정해지고 집기 시간도 길어져 SmolVLA는 기본 정밀도, VLA-0-Smol은 BF16을 유지했습니다.

최대 VRAM은 추론 프로세스 기준으로 측정했습니다. VLA-0-Smol의 측정값에는 vLLM이 `gpu_memory_utilization=0.05` 설정으로 미리 확보한 메모리도 포함됩니다.

#### 추가 실험과 선택 근거

| 실험 | 결과 |
|---|---|
| 시각 토큰 90% 유지 | SmolVLA는 3회 모두 복귀 중 집게가 열렸습니다. VLA-0-Smol은 5회 모두 성공했지만(21.980 ± 0.166초) 동작이 불안정해 두 모델 모두 시각 토큰을 100% 유지했습니다. |
| 시각 특징 완전 일치 캐싱 | 입력이 완전히 같을 때만 이전 영상의 특징을 재사용했습니다. 이전 실험에서는 팔을 따라 손목 카메라의 시점이 바뀌어 SmolVLA(0/30)와 VLA-0-Smol(0/80) 모두 캐시 적중이 없었습니다. |
| VLA-0-Smol 추측 디코딩 | 앞서 나온 토큰 패턴으로 다음 토큰 3개를 제안하고 모델이 한 번에 검증하도록 했습니다. 추론 지연시간은 544.977 ± 5.558 ms로 줄었지만 집기 시간은 23.060 ± 0.542초로 늘어(5/5 성공) 기존 스트리밍을 유지했습니다. |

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
