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
- **추론 최적화** — 비동기 SmolVLA에 `torch.compile`과 TF32를 적용해 추론 지연시간을 **58.2%** 줄였습니다. 단일 집기 과제에서 팔이 복귀하기까지 평균 **16.987초**가 걸렸습니다.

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

0° 시범에 학습 데이터가 쏠리지 않도록 33개 시나리오를 한 번씩 기록했습니다. 30 Hz로 수집한 **큐브 시범 12개와 레고 시범 21개**로 총 16,213프레임을 구성했습니다.

- **큐브** — 세 색상 모두 0°와 ±30°를 기록했습니다. 손목 회전 방향의 편향을 줄이기 위해 빨간색과 초록색은 +45°, 파란색은 −45°를 추가했습니다.
- **레고** — 직사각형 블록의 짧은 면에 맞춰 손목을 양방향으로 돌리도록 색상별로 0°, ±30°, ±45°, ±60°를 기록했습니다.

각 프레임에 손목 RGB 영상, 현재 관절 상태, 물체별 언어 명령과 목표 각도 6개(팔 5축과 집게, 라디안)를 연결했습니다. 같은 33개 에피소드를 SmolVLA와 VLA-0-Smol에는 LeRobot 형식으로, TinyVLA에는 HDF5 형식으로 제공했습니다.

| 모델 | 학습 스텝 | 배치 크기 | 손실 함수 | 20K 최종 손실 |
|---|---:|---:|---|---:|
| SmolVLA | 20,000 | 64 | Flow Matching | 0.00086 |
| VLA-0-Smol | 20,000 | 16 | Token Cross-Entropy | 0.00151 |
| TinyVLA | 20,000 | 16 | Diffusion | 0.05420 |

![SmolVLA, TinyVLA, VLA-0-Smol 20,000스텝 학습 손실](media/fig_training_loss_20k.png)

#### 모델 선택 · 흰 레고

손실 함수가 달라 학습 곡선은 각 모델의 수렴 추이를 확인하는 데 사용했습니다. 추론과 실행 성능은 RTX 6000 Ada에서 흰 레고 한 개를 대상으로 초기 조건과 시드(`42`)를 고정해 비교했습니다. 각도별 일반화 성능은 평가에서 제외했습니다.

Isaac Sim에서 60초 안에 레고를 잡은 채 팔이 HOME으로 돌아오면 성공으로 기록했습니다.

집기 시간은 탐색과 운반을 제외하고 집기 시작부터 팔이 복귀할 때까지 Isaac Sim에서 흐른 시간입니다. 성공한 시행의 평균 ± 표본 표준편차를 표시했으며, 추론 지연시간은 각 시행에서 요청별 지연시간의 중앙값을 구한 뒤 집계했습니다.

| 모델 | 행동 생성 방식 | 실행 방식 | 성공률 | 집기 및 복귀 시간 | 최대 VRAM |
|---|---|---|---:|---:|---:|
| **SmolVLA** | 플로우 매칭 | 비동기 · 50스텝 | 100% (10/10) | **17.360 ± 0.397초** | 1,760 MiB |
| VLA-0-Smol | 숫자 토큰(0–511) 자기회귀 생성 | 스트리밍 비동기 · 8스텝 | 100% (10/10) | 21.090 ± 0.549초 | 3,892 MiB |
| TinyVLA | 디퓨전 | 동기 · 10스텝 | 접근 실패 | 60초 초과 | — |

SmolVLA와 VLA-0-Smol은 모두 10회 연속 성공했습니다. 두 설정을 비교했을 때 평균 집기 시간이 **3.730초** 짧고 최대 VRAM 사용량이 **2,132 MiB** 적은 **SmolVLA**를 채택했습니다. TinyVLA는 접근 단계에서 목표 궤적을 따라가지 못해 제한 시간을 넘겼습니다.

#### 실행 방식별 집기 시간과 명령 대기시간

| 모델 | 실행 방식 | 집기 및 복귀 (시뮬레이션 시간) | 누적 명령 대기 (실제 시간) |
|---|---|---:|---:|
| SmolVLA | 동기 | 17.860 ± 0.088초 | 4.574 ± 0.026초 |
| SmolVLA | 비동기 | 17.360 ± 0.397초 | 0.489 ± 0.012초 |
| VLA-0-Smol | 동기 | 28.122 ± 0.862초 | 49.766 ± 1.871초 |
| VLA-0-Smol | 비동기 | 26.202 ± 0.731초 | 38.399 ± 0.799초 |
| VLA-0-Smol | 스트리밍 비동기 | 21.090 ± 0.549초 | 15.635 ± 0.684초 |

다섯 설정 모두 10회씩 성공했습니다. 명령 대기시간은 각 시행에서 제어기가 다음 명령을 기다린 실제 시간을 합산한 값입니다. 시뮬레이션 시계와 실제 시계의 진행 속도가 달라 두 열의 시간을 직접 더하거나 빼지 않습니다.

- **SmolVLA** — 동기 방식은 50스텝을 모두 실행한 뒤 다음 청크를 요청합니다. 비동기 방식은 팔이 움직이는 동안 다음 청크를 계산해 동기 대비 명령 대기시간을 **89.3%** 줄였습니다.
- **VLA-0-Smol** — 스트리밍은 8스텝 전체가 완성되기 전에 첫 스텝의 관절과 집게 목표값부터 전달합니다. 동기 대비 명령 대기시간은 **68.6%**, 시뮬레이션 집기 시간은 **25.0%** 줄었습니다.

#### SmolVLA 연산 최적화 · 비동기

| 설정 | 성공률 | 추론 지연시간 | 집기 및 복귀 시간 |
|---|---:|---:|---:|
| 기본 설정 | 100% (10/10) | 274.472 ± 3.074 ms | 17.360 ± 0.397초 |
| 디노이징 5회 | 80% (4/5) | 167.199 ± 2.503 ms | 17.925 ± 0.148초 |
| **`torch.compile` + TF32** | **100% (5/5)** | **114.636 ± 3.996 ms** | **16.987 ± 0.384초** |

- **디노이징** — SmolVLA는 50스텝의 동작을 한꺼번에 생성하고 10번에 걸쳐 다듬습니다. 5번으로 줄이면 추론은 빨라졌지만 복귀 중 집게가 한 번 열렸고, 성공한 시행도 평균 집기 시간이 길어져 10회를 유지했습니다.
- **컴파일과 TF32** — 디노이징 10회를 유지하고 `torch.compile`과 TF32를 함께 적용해 추론 지연시간을 **58.2%** 줄였습니다. 비동기 실행에서는 팔이 움직이는 동안 다음 동작을 계산하므로 평균 집기 시간은 **0.373초(2.1%)** 줄었습니다.

#### 디코더 정밀도와 GPU 메모리

| 모델 | 정밀도 | 성공률 | 추론 지연시간 | 최대 VRAM | 집기 및 복귀 시간 |
|---|---|---:|---:|---:|---:|
| SmolVLA · 비동기 | 기본 | 100% (10/10) | 274.472 ± 3.074 ms | 1,760 MiB | 17.360 ± 0.397초 |
| SmolVLA · 비동기 | FP8 | 100% (5/5) | 298.325 ± 1.230 ms | 1,746 MiB | 17.813 ± 0.325초 |
| VLA-0-Smol · 스트리밍 비동기 | BF16 | 100% (10/10) | 624.460 ± 7.348 ms | 3,892 MiB | 21.090 ± 0.549초 |
| VLA-0-Smol · 스트리밍 비동기 | FP8 | 100% (5/5) | 572.957 ± 19.169 ms | 4,144 MiB | 21.700 ± 0.359초 |

SmolVLA는 FP8에서 VRAM을 14 MiB 절약했지만 추론이 느려졌습니다. VLA-0-Smol은 추론이 빨라졌지만 VRAM을 252 MiB 더 사용했습니다. 두 모델 모두 동작이 불안정해지고 집기 시간이 길어져 SmolVLA는 기본 정밀도, VLA-0-Smol은 BF16을 유지했습니다.

최대 VRAM은 추론 프로세스 기준으로 측정했습니다. VLA-0-Smol의 측정값에는 vLLM이 `gpu_memory_utilization=0.05` 설정으로 미리 확보한 메모리도 포함됩니다.

#### 추가 실험과 선택 근거

| 실험 | 결과 |
|---|---|
| 시각 토큰 90% 유지 | SmolVLA는 3회 모두 복귀 중 집게가 열렸습니다. VLA-0-Smol은 5회 모두 성공했지만(21.980 ± 0.166초) 동작이 불안정해 두 모델 모두 시각 토큰을 100% 유지했습니다. |
| VLA-0-Smol 추측 디코딩 | 앞서 나온 토큰 패턴으로 다음 토큰 3개를 제안하고 모델이 한 번에 검증하도록 했습니다. 추론 지연시간은 544.977 ± 5.558 ms로 줄었지만 집기 시간은 23.060 ± 0.542초로 늘어(5/5 성공) 기존 스트리밍을 유지했습니다. |

#### 시각 특징 완전 일치 캐싱

손목 영상 입력이 완전히 같을 때만 이전에 계산한 시각 특징을 재사용했습니다. 아래 표는 33개 에피소드로 재학습한 모델의 측정값입니다.

| 모델 | 집기 및 복귀 시간 | 추론 지연시간 | 최대 VRAM |
|---|---:|---:|---:|
| SmolVLA | 18.233 ± 0.424초 | 274.189 ± 1.796 ms | 1,772 MiB |
| VLA-0-Smol | 22.033초 | 602.737 ms | 3,892 MiB |

팔이 움직이면서 손목 카메라 시점이 계속 바뀌기 때문에 동일 입력이 거의 발생하지 않았고, 캐싱을 켜도 두 모델 모두 평균 집기 시간이 줄지 않았습니다. 이전 실험에서 기록한 캐시 적중 횟수는 SmolVLA 0/30회, VLA-0-Smol 0/80회였습니다.

#### 최종 채택 설정

**SmolVLA 20K**에 비동기 실행(청크 50), 디노이징 10회, `torch.compile`과 TF32를 적용했습니다. 디코더는 기본 정밀도, 시각 토큰은 100%로 유지하고 시각 특징 캐시는 비활성화했습니다.

5회 모두 성공했으며 평균 집기 시간은 **16.987 ± 0.384초**, 추론 지연시간은 **114.636 ± 3.996 ms**, 최대 VRAM은 **1,760 MiB**였습니다.

---

## 한계 및 향후 계획

- **실물 이식** — 카메라와 팔의 좌표계를 보정하고 수거통 투입 궤적을 실물 JetRover에서 검증합니다.
- **파지 판정** — `ReturnHold`는 팔의 복귀를 감지합니다. 물체가 집게에 남아 있는지는 영상이나 서보 부하로 별도 판정할 계획입니다.
- **취약 클래스 보강** — 재현율이 상대적으로 낮은 파란 큐브(80.0%)의 접근 데이터를 보강하고 동일한 조건에서 반복 측정 횟수를 늘릴 계획입니다.

---

## 라이선스 및 출처

- **자체 코드 및 설정**: [AGPL-3.0-only](LICENSE)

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
