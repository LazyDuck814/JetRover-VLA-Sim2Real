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

30 Hz로 수집한 **큐브 시범 12개와 레고 시범 21개**로 총 16,213프레임을 구성했습니다.

각 프레임에 손목 RGB 영상, 현재 관절 상태, 물체별 언어 명령과 목표 각도 6개(팔 5축과 집게, 라디안)를 연결했습니다. 같은 33개 에피소드를 SmolVLA와 VLA-0-Smol에는 LeRobot 형식으로, TinyVLA에는 HDF5 형식으로 제공했습니다.

| 모델 | 학습 스텝 | 배치 크기 | 손실 함수 | 20K 최종 손실 |
|---|---:|---:|---|---:|
| SmolVLA | 20,000 | 64 | Flow Matching | 0.00086 |
| VLA-0-Smol | 20,000 | 16 | Token Cross-Entropy | 0.00151 |
| TinyVLA | 20,000 | 16 | Diffusion | 0.05420 |

![SmolVLA, TinyVLA, VLA-0-Smol 20,000스텝 학습 손실](media/fig_training_loss_20k.png)

#### 모델 선택 · 흰 레고

추론과 실행 성능은 RTX 6000 Ada에서 흰 레고 한 개를 대상으로 초기 조건과 시드(`42`)를 고정해 비교했습니다. 각도별 일반화 성능은 평가에서 제외했습니다.

Isaac Sim에서 60초 안에 레고를 잡은 채 팔이 HOME으로 돌아오면 성공으로 기록했습니다.

집기 시간은 탐색과 운반을 제외하고 집기 시작부터 팔이 복귀할 때까지 Isaac Sim에서 흐른 시간입니다. 성공한 시행의 평균 ± 표본 표준편차를 표시했으며, 추론 지연시간은 각 시행에서 서버가 실제 시간으로 측정한 요청별 추론 시간의 중앙값을 구한 뒤 집계했습니다.

| 모델 | 행동 생성 방식 | 실행 방식 | 성공률 | 집기 및 복귀 시간 | 최대 VRAM |
|---|---|---|---:|---:|---:|
| **SmolVLA** | 플로우 매칭 | 비동기 · 50스텝 · `torch.compile` + TF32 | 100% (5/5) | **16.987 ± 0.384초** | 1,760 MiB |
| VLA-0-Smol | 숫자 토큰(0–511) 자기회귀 생성 | 스트리밍 비동기 · 8스텝 · FP16 | 100% (5/5) | 20.993 ± 0.487초 | 3,636 MiB |
| TinyVLA | 디퓨전 | 동기 · 10스텝 | 접근 실패 | 60초 초과 | — |

20K 체크포인트에서 SmolVLA와 VLA-0-Smol은 위 설정으로 각각 5회 모두 성공했습니다. 평균 집기 시간이 **4.006초** 짧고 최대 VRAM 사용량이 **1,876 MiB** 적은 **SmolVLA**를 수거 시스템에 채택했습니다.

TinyVLA는 20K에서 접근 중 제한 시간을 넘겼습니다. 80K까지 추가 학습한 결과 학습 손실은 0.0542에서 0.0237로 감소했고 접근과 복귀 동작이 개선됐습니다. 다만 하강 깊이가 부족하고 손목 회전과 집게 개폐 시점이 불안정해 집기에 실패했습니다.

#### 실행 방식별 집기 시간과 명령 대기시간

| 모델 | 실행 방식 | 집기 및 복귀 (시뮬레이션 시간) | 누적 명령 대기 (실제 시간) |
|---|---|---:|---:|
| SmolVLA | 동기 | 17.860 ± 0.088초 | 4.574 ± 0.026초 |
| SmolVLA | 비동기 | 17.360 ± 0.397초 | 0.489 ± 0.012초 |
| VLA-0-Smol | 동기 | 28.122 ± 0.862초 | 49.766 ± 1.871초 |
| VLA-0-Smol | 비동기 | 26.340 ± 0.562초 | 40.565 ± 0.832초 |
| VLA-0-Smol | 스트리밍 비동기 | 21.427 ± 0.649초 | 19.396 ± 0.985초 |

다섯 설정 모두 10회씩 성공했습니다. 명령 대기시간은 각 시행에서 제어기가 다음 명령을 기다린 실제 시간을 합산한 값입니다.

- **SmolVLA** — 동기 방식은 50스텝을 모두 실행한 뒤 다음 청크를 요청합니다. 비동기 방식은 팔이 움직이는 동안 다음 청크를 계산해 동기 대비 명령 대기시간을 **89.3%** 줄였습니다.
- **VLA-0-Smol** — 스트리밍은 8스텝 전체가 완성되기 전에 첫 스텝의 관절과 집게 목표값부터 전달합니다. 동기 대비 명령 대기시간은 **61.0%**, 시뮬레이션 집기 시간은 **23.8%** 줄었습니다.

#### SmolVLA 연산 최적화 · 비동기

| 설정 | 성공률 | 추론 지연시간 | 집기 및 복귀 시간 |
|---|---:|---:|---:|
| 기본 설정 | 100% (10/10) | 274.472 ± 3.074 ms | 17.360 ± 0.397초 |
| 디노이징 5회 | 80% (4/5) | 167.199 ± 2.503 ms | 17.925 ± 0.148초 |
| **`torch.compile` + TF32** | **100% (5/5)** | **114.636 ± 3.996 ms** | **16.987 ± 0.384초** |

- **디노이징** — SmolVLA는 50스텝의 동작을 한꺼번에 생성하고 10번에 걸쳐 다듬습니다. 5번으로 줄이면 추론은 빨라졌지만 복귀 중 집게가 한 번 열렸고, 성공한 시행도 평균 집기 시간이 길어져 10회를 유지했습니다.
- **컴파일과 TF32** — 디노이징 10회를 유지하고 `torch.compile`과 TF32를 함께 적용해 추론 지연시간을 **58.2%** 줄였습니다. 비동기 실행에서는 팔이 움직이는 동안 다음 동작을 계산하므로 평균 집기 시간은 **0.373초(2.1%)** 줄었습니다.

#### 연산 설정별 집기 성능과 GPU 메모리

| 모델 | 설정 | 성공률 | 추론 지연시간 | 최대 VRAM | 집기 및 복귀 시간 |
|---|---|---:|---:|---:|---:|
| SmolVLA · 비동기 | `torch.compile` + TF32 | 100% (5/5) | 114.636 ± 3.996 ms | 1,760 MiB | 16.987 ± 0.384초 |
| SmolVLA · 비동기 | `torch.compile` + 디코더 FP16 | 100% (5/5) | 118.435 ± 0.531 ms | 1,900 MiB | 17.413 ± 0.395초 |
| SmolVLA · 비동기 | `torch.compile` + 디코더 INT8 | 100% (5/5) | 300.470 ± 2.140 ms | 1,730 MiB | 17.427 ± 0.684초 |
| VLA-0-Smol · 스트리밍 비동기 | BF16 | 100% (10/10) | 608.802 ± 3.485 ms | 3,892 MiB | 21.427 ± 0.649초 |
| VLA-0-Smol · 스트리밍 비동기 | FP16 | 100% (5/5) | 660.613 ± 6.256 ms | 3,636 MiB | 20.993 ± 0.487초 |
| VLA-0-Smol · 스트리밍 비동기 | INT8 | 100% (5/5) | 604.323 ± 3.072 ms | 3,814 MiB | 21.067 ± 0.399초 |

- **SmolVLA** — 세 설정 모두 디노이징에 `torch.compile`을 적용했습니다. TF32에서 평균 집기 시간과 추론 지연시간이 가장 짧았습니다. 디코더 INT8은 TF32 대비 최대 VRAM을 30 MiB 줄였지만 추론 지연시간이 300.470 ms로 늘었습니다.
- **VLA-0-Smol** — FP16은 BF16보다 추론 지연시간이 길었지만 평균 집기 시간이 가장 짧고 최대 VRAM 사용량도 가장 적어 선정했습니다. BF16 대비 최대 VRAM은 256 MiB 줄었습니다.

최대 VRAM은 추론 프로세스 기준으로 측정했습니다. VLA-0-Smol의 측정값에는 vLLM이 `gpu_memory_utilization=0.05` 설정으로 미리 확보한 메모리도 포함됩니다.

#### 추가 실험과 선택 근거

| 실험 | 결과 |
|---|---|
| 시각 토큰 90% 유지 | SmolVLA는 3회 모두 복귀 중 집게가 열려 실패했습니다(0/3). VLA-0-Smol은 5회 모두 성공했습니다(21.020 ± 0.330초). |
| 시각 토큰 70% 유지 · VLA-0-Smol | 5회 중 4회 성공했습니다(21.233 ± 0.594초). 시행마다 손목 회전각이 달랐고, 한 번은 복귀 중 행동 토큰이 허용 범위를 벗어나 실행이 중단됐습니다. |
| VLA-0-Smol 추측 디코딩 | 앞서 나온 토큰 패턴으로 다음 토큰 3개를 제안하고 모델이 한 번에 검증하도록 했습니다. 추론 지연시간은 543.569 ± 5.533 ms로 줄었지만 집기 시간은 22.247 ± 0.592초로 늘어(5/5 성공) 기존 스트리밍을 유지했습니다. |

#### 시각 특징 완전 일치 캐싱

손목 영상이 완전히 같을 때만 이전에 계산한 시각 특징을 재사용했습니다. 팔을 따라 카메라 시점이 바뀌면서 두 모델 모두 캐시 적중이 없었습니다.

| 모델 | 캐시 적중 / 조회 | 집기 시간 | 추론 지연시간 | 최대 VRAM |
|---|---:|---:|---:|---:|
| SmolVLA | 0/30 | 18.233 ± 0.424초 | 274.189 ± 1.796 ms | 1,772 MiB |
| VLA-0-Smol | 0/84 | 21.767초 | 612.770 ms | 3,892 MiB |

VLA-0-Smol의 캐싱 결과는 한 번의 집기 실험에서 측정했습니다.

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
