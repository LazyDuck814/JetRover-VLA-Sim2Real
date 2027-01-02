# JetRover VLA · Sim-to-Real

[English](README.md) · **한국어**

`ROS 2 Jazzy` · `NVIDIA Isaac Sim` · `Nav2` · `SLAM Toolbox` · `YOLO26n` · `SmolVLA` · `PyTorch`

사전 지도 없는 실내 환경에서 JetRover가 지정된 레고와 큐브를 자율 탐색·수거해 수거통에 투입한 뒤 출발점으로 복귀하는 모바일 매니퓰레이션 시스템이다.

ROS 2 스택이 탐색·주행·시각 정렬을 담당하고, **SmolVLA**가 손목 RGB 영상·관절 상태·언어 지시로부터 6축 집기 동작을 생성한다.

![Isaac Sim과 RViz에서 본 자율 수거 과정](media/demo.gif)

---

## 핵심 성과 요약

- **전 과정 자율 정리 파이프라인 통합** — NVIDIA Isaac Sim + ROS 2 Jazzy 환경에서 SLAM 지도 생성, 프론티어 탐색, 손목 RGB-D 정밀 정렬, 비동기 SmolVLA 집기, 역기구학 기반 수거통 투입, 출발점 복귀를 단일 흐름으로 통합
- **YOLO26n 객체 탐지** — 수거통 포함 7개 클래스 기준 mAP50 **98.3%**, mAP50–95 84.7%, 추론 속도 **1.8 ms/장**
- **회전각별 집기 데이터셋** — 33개 시나리오를 각 1회 기록한 **33개 에피소드(16,213프레임)**로 경량 VLA 4종 학습·비교
- **추론 최적화** — 비동기 SmolVLA에 `torch.compile` + TF32 적용, 추론 지연 **58.2% 단축** 및 단일 집기·복귀 평균 **16.987초** 달성

---

## 시스템 아키텍처

![시스템 아키텍처](media/system_architecture_ko.png)

수거통 위치를 지도에 등록하면 미션 관리자가 수거 대상을 순차 선택한다. Nav2가 대상 부근까지 주행한 뒤 `velocity_gate`가 손목 카메라 정렬 제어기의 속도 명령만 차체에 전달한다. 정렬 완료 후 SmolVLA가 물체를 집고, 수거통 도착 시 역기구학으로 생성한 7개 경유점을 따라 내려가 물체를 투입한다.

### 패키지 구성

| 패키지 | 담당 역할 |
|---|---|
| [jetrover_bringup](src/jetrover_bringup/README.md) | 전체 수거 상태 머신, 대상 선택 및 배타적 속도 전환(`velocity_gate`) |
| [jetrover_navigation](src/jetrover_navigation/README.md) | 2D SLAM, Python 브리지 기반 C++ 프론티어 탐색기 제어, Nav2 경로 추종 |
| [jetrover_vision](src/jetrover_vision/README.md) | YOLO26n 7종 탐지, RGB-D 3D 지도 좌표 등록 및 근거리 시각 정렬 |
| [jetrover_manipulation](src/jetrover_manipulation/README.md) | SmolVLA 비동기 추론, HOME 복귀 감지와 집게 유지(`ReturnHold`), 역기구학 기반 투입 |
| [frontier_exploration_ros2](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md) | C++ 프론티어 탐색기 커스텀 포크 (맵 처리·선점·억제 관련 10개 파일 수정) |

---

## 모델 비교 및 추론 최적화

### 1. YOLO26n 객체 탐지

손목 카메라로 접근 장면 300장(6종 × 5개 경로 × 10장)을 추가 수집해 클래스별 4개 경로를 학습(240장), 1개 경로를 검증(60장)에 배정하고 기존 빨간 큐브 데이터와 병합해 7개 클래스를 구성했다.

검증셋 · 이미지 150장, 객체 145개 · 추론 **1.8 ms/장**

| 대상 | 정밀도 | 재현율 | mAP50 | mAP50–95 |
|---|---:|---:|---:|---:|
| **전체 7종** | 90.6% | 96.6% | **98.3%** | 84.7% |
| 파란 큐브 (15개) | 84.9% | 80.0% | 92.9% | 73.7% |

### 2. 경량 VLA 4종 비교 (20,000스텝)

30 Hz로 수집한 **큐브 시범 12개 + 레고 시범 21개**(총 16,213프레임)로 네 모델을 학습했다. 각 프레임은 손목 RGB 영상, 현재 관절 상태, 물체별 언어 명령과 목표 각도 6개(팔 5축 + 집게, rad)로 구성되며, 동일한 33개 에피소드를 SmolVLA·VLA-0-Smol·X-VLA에는 LeRobot 형식, TinyVLA에는 HDF5 형식으로 변환했다.

| 모델 | 학습 스텝 | 배치 크기 | 손실 함수 | 20K 최종 손실 |
|---|---:|---:|---|---:|
| SmolVLA | 20,000 | 64 | Flow Matching | 0.00086 |
| VLA-0-Smol | 20,000 | 16 | Token Cross-Entropy | 0.00151 |
| TinyVLA | 20,000 | 16 | Diffusion | 0.05420 |
| X-VLA | 20,000 | 16 | Flow Matching (Action MSE) | 0.00004 |

<img src="media/fig_training_loss_20k_2x2.png" width="700" alt="SmolVLA, VLA-0-Smol, TinyVLA, X-VLA 20,000스텝 학습 손실">

[X-VLA](https://huggingface.co/lerobot/xvla-base)는 한 번에 30스텝의 행동을 예측한다. 그래프의 세로축은 로그 척도이며, 모델별 손실 함수가 달라 각 곡선의 수렴 추이를 중심으로 확인했다.

#### 모델 선택 · 흰 레고

RTX 6000 Ada에서 흰 레고 1개를 대상으로 초기 조건과 시드(`42`)를 고정해 추론·실행 성능을 비교했다. Isaac Sim 기준 60초 이내에 레고를 파지한 채 팔이 HOME으로 복귀하면 성공으로 판정했다.

집기 시간은 탐색·운반을 제외하고 집기 시작부터 팔 복귀까지의 시뮬레이션 시간이며, 성공 시행의 평균 ± 표본 표준편차로 표기했다. 추론 지연시간은 시행별 서버 추론 시간(실제 시간)의 중앙값을 구한 뒤 시행 간 평균을 냈다.

| 모델 | 행동 생성 방식 | 실행 방식 | 성공률 | 집기 및 복귀 시간 | 최대 VRAM |
|---|---|---|---:|---:|---:|
| **SmolVLA** | 플로우 매칭 | 비동기 · 50스텝 · `torch.compile` + TF32 | 100% (5/5) | **16.987 ± 0.384초** | 1,760 MiB |
| VLA-0-Smol | 숫자 토큰(0–511) 자기회귀 생성 | 스트리밍 비동기 · 8스텝 · FP16 | 100% (5/5) | 20.993 ± 0.487초 | 3,636 MiB |
| X-VLA | 소프트 프롬프트 기반 플로우 매칭 | 비동기 · 30스텝 · `torch.compile` + BF16 | 100% (5/5) | 17.713 ± 0.756초 | 2,398 MiB |
| TinyVLA | 디퓨전 | 동기 · 10스텝 | 접근 실패 | 60초 초과 | — |

20K에서 SmolVLA, VLA-0-Smol, X-VLA의 선정 조합은 모두 5/5 성공했다. 타깃 온보드 환경(Jetson Orin NX 16GB, YOLO26n 동시 구동)을 고려했을 때 평균 집기 시간·추론 지연·최대 VRAM 모두 가장 우수한 **SmolVLA**를 최종 채택했다(X-VLA 선정 조합 대비 집기 시간 **0.726초** 단축, VRAM **638 MiB** 절감).

TinyVLA는 20K에서 접근 중 시간 초과로 실패했다. 80K까지 추가 학습해 손실이 0.0542 → 0.0237로 낮아지고 접근·복귀 동작은 개선됐으나, 하강 깊이 부족과 손목 회전·집게 개폐 시점 불안정으로 최종 집기에 실패했다.

#### 실행 방식별 집기 시간

| 모델 | 동기 | 비동기 | 스트리밍 비동기 |
|---|---:|---:|---:|
| SmolVLA | 17.860 ± 0.088초 | **17.360 ± 0.397초** | — |
| VLA-0-Smol | 28.122 ± 0.862초 | 26.340 ± 0.562초 | **21.427 ± 0.649초** |
| X-VLA | 18.383 ± 0.088초 | **16.647 ± 0.114초** | — |

일곱 설정 모두 10/10 성공했다.

- **SmolVLA** — 50스텝을 모두 소진한 뒤 요청하는 동기 방식 대신, 팔 이동 중 다음 청크를 계산하는 비동기 실행으로 평균 집기 시간 **0.500초(2.8%) 단축**
- **VLA-0-Smol** — 8스텝 전체가 완성되기 전에 첫 스텝의 관절·집게 목표값부터 전달하는 스트리밍 적용, 동기 대비 평균 집기 시간 **23.8% 단축**
- **X-VLA** — FP32에서 30스텝 청크를 비동기로 실행해 동기 대비 평균 집기 시간 **1.736초(9.4%) 단축**

#### SmolVLA 연산 최적화 · 비동기

| 설정 | 성공률 | 추론 지연시간 | 집기 및 복귀 시간 |
|---|---:|---:|---:|
| 기본 설정 | 100% (10/10) | 274.472 ± 3.074 ms | 17.360 ± 0.397초 |
| 디노이징 5회 | 80% (4/5) | 167.199 ± 2.503 ms | 17.925 ± 0.148초 |
| **`torch.compile` + TF32** | **100% (5/5)** | **114.636 ± 3.996 ms** | **16.987 ± 0.384초** |

- **디노이징** — 10회 → 5회 축소 시 추론 지연은 줄었으나 복귀 중 집게 개방 1회 발생 및 성공 시행 평균 시간 증가 → **10회 유지**
- **컴파일 + TF32** — 디노이징 10회 유지 상태에서 `torch.compile` + TF32 적용 시 추론 지연 **58.2% 단축**, 비동기 중첩 실행 환경에서 평균 집기 시간 **0.373초(2.1%) 단축**

#### 연산 설정별 집기 성능과 GPU 메모리

| 모델 | 설정 | 성공률 | 추론 지연시간 | 최대 VRAM | 집기 및 복귀 시간 |
|---|---|---:|---:|---:|---:|
| SmolVLA · 비동기 | `torch.compile` + TF32 | 100% (5/5) | 114.636 ± 3.996 ms | 1,760 MiB | 16.987 ± 0.384초 |
| SmolVLA · 비동기 | `torch.compile` + 디코더 FP16 | 100% (5/5) | 118.435 ± 0.531 ms | 1,900 MiB | 17.413 ± 0.395초 |
| SmolVLA · 비동기 | `torch.compile` + 디코더 INT8 | 100% (5/5) | 300.470 ± 2.140 ms | 1,730 MiB | 17.427 ± 0.684초 |
| VLA-0-Smol · 스트리밍 비동기 | BF16 | 100% (10/10) | 608.802 ± 3.485 ms | 3,892 MiB | 21.427 ± 0.649초 |
| VLA-0-Smol · 스트리밍 비동기 | FP16 | 100% (5/5) | 660.613 ± 6.256 ms | 3,636 MiB | 20.993 ± 0.487초 |
| VLA-0-Smol · 스트리밍 비동기 | INT8 | 100% (5/5) | 604.323 ± 3.072 ms | 3,814 MiB | 21.067 ± 0.399초 |
| X-VLA · 비동기 | FP32 · 디노이징 10회 | 100% (10/10) | 232.538 ± 4.002 ms | 4,038 MiB | 16.647 ± 0.114초 |
| X-VLA · 비동기 | FP32 · 디노이징 5회 | 100% (5/5) | 172.498 ± 2.157 ms | 4,038 MiB | 16.687 ± 0.045초 |
| X-VLA · 비동기 | `torch.compile` + TF32 | 100% (5/5) | 174.315 ± 6.942 ms | 4,232 MiB | 16.613 ± 0.185초 |
| X-VLA · 비동기 | `torch.compile` + BF16 | 100% (5/5) | 173.070 ± 3.917 ms | 2,398 MiB | 17.713 ± 0.756초 |
| X-VLA · 비동기 | `torch.compile` + BF16 + 행동 Transformer 가중치 INT8 | 100% (5/5) | 1,393.589 ± 7.332 ms | 2,404 MiB | 18.780 ± 0.602초 |

- **SmolVLA** — 세 설정 모두 디노이징에 `torch.compile` 적용. TF32가 평균 집기 시간과 추론 지연 모두 최단. 디코더 INT8은 VRAM을 30 MiB 줄였으나 추론 지연이 300.470 ms로 증가
- **VLA-0-Smol** — FP16은 BF16 대비 추론 지연이 늘었으나 평균 집기 시간이 가장 짧고 최대 VRAM도 256 MiB 절감되어 후보 설정으로 선정
- **X-VLA** — FP32 디노이징 10회 → 5회 축소 시 추론 지연 약 60 ms 감소, 집기 시간 차이 0.040초. `torch.compile` + TF32는 16.613초로 가장 빠르나 VRAM을 4,232 MiB 점유. 온보드 메모리 제약을 고려해 디노이징 10회를 유지한 `torch.compile` + BF16을 후보로 선정(기본 FP32 대비 VRAM **40.6%**, 추론 지연 **25.6%** 절감; 일부 구간 미세 역방향 보정·머뭇거림으로 집기 시간 1.066초 증가). 행동 Transformer 가중치 INT8 양자화 추가 시 VRAM 절감 없이 추론 지연 약 8.05배 증가

최대 VRAM은 추론 프로세스 기준으로 측정했으며, VLA-0-Smol 수치에는 vLLM이 `gpu_memory_utilization=0.05`로 사전 확보한 메모리가 포함된다.

#### 추가 실험과 선택 근거

| 실험 | 결과 및 판단 |
|---|---|
| 시각 토큰 90% 유지 | SmolVLA 0/3 실패(복귀 중 집게 개방). VLA-0-Smol 5/5 성공(21.020 ± 0.330초)이나 오차 범위 내 미미한 차이에 그쳐 두 모델 모두 **100% 유지** |
| 시각 토큰 70% 유지 · VLA-0-Smol | 4/5 성공(21.233 ± 0.594초). 시행별 손목 회전각 편차 발생, 1회는 복귀 중 행동 토큰 범위 초과로 중단 → **미채택** |
| 시각 토큰 90%·70% 유지 · X-VLA | 손목 토큰 50개 중 45개(90%)·35개(70%) 유지 시 각각 5/5 성공(16.567 ± 0.207초 · 16.567 ± 0.033초). 추론 지연(232.932 · 234.366 ms)이 기본값(232.538 ms)보다 줄지 않아 **100% 유지** |
| VLA-0-Smol 추측 디코딩 | 이전 토큰 패턴 기반 3토큰 선제안·일괄 검증 적용. 추론 지연 543.569 ± 5.533 ms로 단축됐으나 집기 시간 22.247 ± 0.592초로 증가(5/5) → **기존 스트리밍 유지** |

#### 시각 특징 완전 일치 캐싱

손목 영상이 완전히 일치할 때만 이전 시각 특징을 재사용하도록 구성했다. 팔 이동에 따라 카메라 시점이 연속 변화하므로 세 모델 모두 캐시 적중이 발생하지 않았다.

| 모델 | 캐시 적중률 | 집기 시간 | 추론 지연시간 | 최대 VRAM |
|---|---:|---:|---:|---:|
| SmolVLA | 0% | 18.233 ± 0.424초 | 274.189 ± 1.796 ms | 1,772 MiB |
| VLA-0-Smol | 0% | 21.767초 | 612.770 ms | 3,892 MiB |
| X-VLA | 0% | 16.500초 | 240.162 ms | 4,040 MiB |

VLA-0-Smol과 X-VLA의 캐싱 결과는 단일 시행 측정값이며, 세 모델 모두 적중이 없어 선정 조합에서는 캐시를 비활성화했다.

#### 최종 채택 설정

**SmolVLA 20K** · 비동기 실행(청크 50) · 디노이징 10회 · `torch.compile` + TF32 · 기본 디코더 정밀도 · 시각 토큰 100% · 시각 특징 캐시 비활성화.

- **성공률**: 100% (5/5) · **평균 집기 시간**: **16.987 ± 0.384초** · **추론 지연**: **114.636 ± 3.996 ms** · **최대 VRAM**: **1,760 MiB**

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
| [X-VLA](https://github.com/2toinf/X-VLA) | Apache-2.0 | 비교 모델 ([lerobot/xvla-base](https://huggingface.co/lerobot/xvla-base)) |
| [TinyVLA](https://github.com/liyaxuanliyaxuan/TinyVLA) | MIT | 비교 모델 |
| [VLA-0](https://github.com/NVlabs/vla0) | [CC BY-NC 4.0](https://github.com/NVlabs/vla0/blob/main/LICENSE) | 참고 모델 구조 |
| [vLLM](https://github.com/vllm-project/vllm) | Apache-2.0 | VLA-0-Smol 추론 서버 |
| NVIDIA Isaac Sim | NVIDIA License | 가상 실내 환경 구축 및 통합 검증 시뮬레이터 |
