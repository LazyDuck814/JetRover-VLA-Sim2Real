# JetRover VLA · Sim-to-Real

[English](README.md) · **한국어**

JetRover가 사전 지도 없이 실내를 탐색하고, 지정한 블록을 하나씩 집어 수거통에 넣습니다. **Nav2**가 지도에 기록된 목표 근처까지 주행하고, **YOLO26n**과 손목 카메라의 깊이 정보로 차체를 정렬합니다. **SmolVLA**는 블록을 집는 팔 동작을 생성합니다.

**Isaac Sim에서 전 과정 시연 완료** · 실물 JetRover 검증 예정

[시연](#시연) · [시스템](#시스템) · [학습](#학습) · [실험 결과](#실험-결과) · [실행](#실행) · [실물 이식](#실물-이식)

## 시연

![Isaac Sim의 블록 수거 동작과 손목 카메라 탐지 결과, RViz 지도](media/demo.gif)

상단에는 로봇과 손목 카메라, 실내 전체가 보입니다. 하단에서는 탐지 상자와 함께 탐색에 따라 확장되는 지도와 주행 경로를 확인할 수 있습니다.

> 시연 영상과 실험 수치는 최종 발표 당시 버전에서 얻었습니다. 현재 공개된 시뮬레이션 코드에서는 팔을 들어 올린 뒤 HOME으로 복귀하는 동안에도 SmolVLA가 팔과 집게의 목표 각도를 예측합니다. 이 변경 이후의 시간은 다시 측정하지 않았습니다.

## 시스템

<details>
<summary>시스템 흐름도 보기</summary>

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

| ROS 2 패키지 | 담당 기능 |
|---|---|
| [bringup](src/jetrover_bringup/README.md) | 수거 대상 선택, 임무 단계 전환, Nav2와 근거리 제어 간 주행 명령 전환 |
| [navigation](src/jetrover_navigation/README.md) | 지도 작성, 프론티어 선정, Smac State Lattice 경로 계획과 Regulated Pure Pursuit 경로 추종 |
| [vision](src/jetrover_vision/README.md) | 탐지 결과의 지도 좌표 변환, 영상 위치와 깊이를 이용한 차체 정렬 |
| [manipulation](src/jetrover_manipulation/README.md) | 정책 서버 실행, 관절 명령 제어, 수거통 투입 궤적 계산 |

### 발견부터 투입까지

1. **탐색과 지도 등록** — 탐지 상자가 화면 안쪽으로 1픽셀 이상 들어오고 깊이와 좌표 변환 정보가 유효하면 위치를 기록합니다. 수거통 위치를 확보한 뒤 수거할 블록을 선택합니다.
2. **접근 전환** — 탐색 중 새로 발견한 대상은 바로 정렬할 수 있습니다. 시뮬레이션에서 좌우와 상단 여백은 블록 10%, 수거통 3%입니다. 이미 기록한 목표로 이동할 때는 도중에 다시 탐지해도 Nav2 경유점에 도착한 뒤 정렬합니다.
3. **정렬과 집기** — 탐지 상자의 수평 중심 오차로 회전합니다. 손목을 집기 자세로 내린 뒤 카메라 깊이 **297 mm**를 목표로 감속합니다. 손목 RGB 영상 한 장, 현재 관절값 6개, 언어 지시를 SmolVLA에 전달합니다.
4. **운반과 투입** — 시뮬레이션에서는 차체 좌표계 기준으로 수거통 앞면까지 **250 mm**를 남기고 정지합니다. 근거리에서 앞면이 사라지면 주행거리로 남은 거리를 추정합니다. 역기구학으로 앞면에서 **52 mm** 안쪽에 집게를 위치시키고 하강한 뒤, 블록을 놓고 팔을 회수합니다.

## 학습

### 객체 탐지

접근 중 손목 영상 300장(6종 × 5개 경로 × 10장)을 추가 수집했습니다. 같은 주행에서 나온 장면이 양쪽에 섞이지 않도록 경로 단위로 학습 240장과 검증 60장을 나눴습니다. 바운딩 박스를 수동으로 표시하고 기존 빨간 큐브 데이터와 병합했습니다.

**YOLO26n 검증** · 수거통 포함 7개 클래스, 이미지 150장, 객체 145개

| 정밀도 | 재현율 | mAP50 | mAP50–95 |
|---:|---:|---:|---:|
| 90.6% | 96.6% | 98.3% | 84.7% |

파란 큐브는 검증 객체 15개에서 재현율 80.0%로 가장 낮았습니다. 다음 수집에서는 파란 큐브의 접근 장면을 우선 보강할 계획입니다.

### 집기 시범 데이터

학습 환경에서 물체 중심을 **X = 255 mm, Y = 0**에 고정하고 Z축 회전각을 바꿨습니다. 직사각형 레고의 짧은 면에 맞춰 손목을 돌리는 동작을 학습하기 위해서입니다. 이 배치 좌표와 접근 시 카메라가 측정하는 정지 깊이는 기준이 다릅니다.

| 대상 | 회전각 | 원본 시범 |
|---|---|---:|
| 빨강·파랑·초록 큐브 | 0°, ±15°, ±30°, +45° | 18개 |
| 흰색·노랑·검정 레고 | 0°, ±15°, ±30°, ±45° | 21개 |

정사각형 큐브에서는 +45°와 −45°가 대칭입니다. 0° 시범 6개는 각각 4회, 나머지 33개는 1회씩 반영했습니다. **원본 39개 → 57개 에피소드 → 26,653프레임**으로 구성했습니다.

30 Hz 기준 시각마다 그 시점까지 들어온 최신 손목 영상과 관절 상태에 목표 관절 명령과 작업 지시를 연결했습니다. 미래 관측이 입력에 섞이지 않도록 했습니다. 동일한 에피소드를 SmolVLA와 VLA-0-Smol에는 LeRobot 형식으로, TinyVLA에는 에피소드별 HDF5 파일로 제공했습니다.

### 집기 모델 비교

세 모델을 각각 20,000스텝 학습했습니다. 배치 크기에 따라 학습 중 본 표본 수가 다르고 손실 함수도 달라, 그래프는 모델별 수렴 추세를 확인하는 데 사용했습니다.

| 모델 | 동작 생성 방식 | 배치 | 20,000스텝 손실 |
|---|---|---:|---:|
| SmolVLA | Flow matching · 50 steps | 64 | 0.000999 |
| TinyVLA | Diffusion policy | 16 | 0.052100 |
| VLA-0-Smol | Autoregressive tokens (0–511) · 8 steps | 16 | 0.000873 |

![VLA 3종의 20,000스텝 학습 손실 추이](media/fig_training_loss_20k.png)

## 실험 결과

### 집기와 복귀를 가장 빨리 마친 모델

**흰 레고 · 20,000스텝 체크포인트 · 시간 측정 조건별 3회 평균**입니다. 탐색과 운반을 제외하고 집기부터 팔의 HOME 복귀까지 시뮬레이션 시간으로 측정했습니다.

| 모델 | 동기 | 비동기 | 스트리밍 비동기 |
|---|---:|---:|---:|
| **SmolVLA** | 19.72 s | **19.55 s** | — |
| VLA-0-Smol | 30.97 s | 29.50 s | 24.62 s |

TinyVLA는 10,000스텝과 20,000스텝 모두 집기에 실패해 완료 시간에서 제외했습니다. SmolVLA 스트리밍은 측정하지 않았습니다.

- **SmolVLA**는 팔 관절 5개와 집게의 목표 각도(rad)를 한 줄로 묶어 50줄을 예측합니다. 30 Hz로 실행하다가 12줄이 남으면 다음 추론을 요청하고, 기다리는 동안 이미 실행한 만큼 새 묶음 앞부분을 건너뜁니다. 비동기 실행으로 평균 0.17초 단축했습니다.
- **VLA-0-Smol**은 8스텝 중 2스텝이 남으면 다음 묶음을 요청했습니다. 스트리밍에서는 한 스텝의 관절 명령이 완성되는 즉시 사용할 수 있어, 전체 묶음을 기다리는 동기식보다 평균 6.35초(20.5%) 단축했습니다.

### 추론 최적화가 전체 동작에 미친 영향

**검은 레고 · SmolVLA 비동기 · 설정별 3회 평균**입니다. 모델 연산은 실제 시간으로, 팔 동작은 시뮬레이션 시간으로 측정했습니다. 최초 컴파일 22.2초는 별도로 측정했습니다.

| SmolVLA | 청크당 연산 | 집기와 복귀 |
|---|---:|---:|
| Async | 270 ms | 18.53 s |
| + `torch.compile` | 116 ms | 18.27 s |
| **+ `torch.compile` + TF32** | **109 ms** | **17.89 s** |

**최종 선택** — SmolVLA 비동기, 50스텝 청크, 12스텝 잔여 시 선요청, 디노이징 10회, 시각 토큰 100%, `torch.compile`과 TF32, 디코더 기본 정밀도를 사용했습니다.

<details>
<summary>추가 실험과 채택하지 않은 설정</summary>

- **디코더 정밀도** — 별도 SmolVLA 실험에서 최대 VRAM은 기본 1,856 MiB, BF16 1,760 MiB, FP8 1,746 MiB, INT8 1,726 MiB였습니다. INT8에서는 하강 중 끊김과 역방향 동작이 관찰됐습니다.
- **추측 디코딩** — VLA-0-Smol에서 n-gram으로 토큰 3개를 미리 제안하자 실제 명령 대기가 8.11초에서 16.46초로 늘었습니다. 시뮬레이션 완료 시간도 24.62초에서 28.67초로 늘었습니다.
- **메모리** — VLA-0-Smol의 vLLM BF16 환경에서는 최대 23,284 MiB를 기록했습니다. 이 측정값은 실행 환경이 할당한 메모리를 포함하므로 추론 서버 설정에 따라 달라집니다.

</details>

## 실행

저장소에는 ROS 2 실행 패키지와 시연 및 평가 결과가 들어 있습니다. 임무를 재현하려면 Isaac Sim 장면과 로봇 에셋, 학습된 가중치를 별도로 준비해야 합니다. 학습 데이터와 모델 비교용 실험 코드는 포함하지 않습니다.

1. ROS 2 Jazzy에 SLAM Toolbox, Nav2와 패키지 의존성을 설치하고 Isaac Sim ROS 2 Bridge를 연결합니다. 장면을 재생해 LiDAR, RGB-D, 관절 상태, 좌표 변환과 시뮬레이션 시계가 제공되는지 확인합니다.
2. 빌드 전에 7개 클래스 YOLO 가중치를 `src/jetrover_vision/weights/best.pt`에 배치합니다. 탐지용 Python 환경에는 Ultralytics와 ROS 2 Python 패키지가 필요합니다.
3. [isaac.yaml](src/jetrover_bringup/config/isaac.yaml)에서 Python과 체크포인트 경로를 지정합니다. 정책 서버에는 CUDA 지원 PyTorch와 LeRobot 0.4.3이 필요합니다. 단독 집기 시험 시 [팔 제어 설정](src/jetrover_manipulation/config/isaac.yaml)도 확인합니다.

| 설정 | 기본 경로 |
|---|---|
| `vision_python` | `/opt/jetrover/.venv-vision/bin/python` |
| `policy_python` | `/opt/jetrover/.venv-smolvla/bin/python` |
| `checkpoint` | `/opt/jetrover/models/smolvla/020000/pretrained_model` |

워크스페이스 루트에서 Bash로 실행합니다. 검은 레고와 노란 레고를 각각 한 번씩 수거하도록 시뮬레이션 주행을 시작합니다. `objects`를 생략하면 첫 수거 후 복귀합니다.

```bash
source /opt/ros/jazzy/setup.bash
chmod +x src/jetrover_bringup/scripts/{mission_manager,velocity_gate,drive_watchdog,check_real_drive,runtime_diagnostics,console_filter}.py
chmod +x src/jetrover_manipulation/scripts/{policy_server,grasp_client,place_client,real_arm_adapter,travel_pose}.py
chmod +x src/jetrover_navigation/scripts/{scan_filter,check_slam,check_navigation,capture_navigation,collision_retreat,request_home,frontier_bridge,map_padding}.py
chmod +x src/jetrover_vision/scripts/{detector,align_target}.py
colcon build --symlink-install --packages-up-to jetrover_bringup
source install/setup.bash
ros2 launch jetrover_bringup isaac_collect.launch.py objects:=blacklego,yellowlego execute:=true
```

[임무 설정](src/jetrover_bringup/README.md)에서 `blacklego`, `yellowlego`, `whitelego`, `redblock`, `blueblock`, `greenblock` 중 중복 없이 1~6개를 지정할 수 있습니다.

## 실물 이식

[ROS 2 Humble 설정](src/jetrover_bringup/config/real.yaml)은 제조사 드라이버와 [서보 어댑터](src/jetrover_manipulation/scripts/real_arm_adapter.py)를 연결합니다. 공개 코드에는 [실물 수거통 투입 궤적](src/jetrover_manipulation/config/bin_drop_real.yaml)도 구현되어 있습니다. 실제 치수와 간섭 여부는 실물에서 보정하고 검증해야 합니다.

- [x] Isaac Sim에서 탐색, 집기, 투입, 복귀 시연
- [ ] 실물 카메라와 팔의 좌표 변환, 서보 펄스와 투입 높이 보정
- [ ] 물체를 계속 잡고 있는지 확인하는 기능 검증. HOME 도달은 팔 위치만 확인하며, 집기 제한 시간 60초가 지나면 빈 집게로도 복귀할 수 있습니다.
- [ ] 물체 배치와 각도를 고정한 반복 실험에서 정지 오차, 파지 유지율, 투입 성공률을 분리해 기록

## 기술 기반과 출처

- 지도 작성과 주행에는 [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/config/mapper_params_online_sync.yaml)와 [Nav2](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/params/nav2_params.yaml)를 사용합니다. 초기 탐색 로직은 [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2)를 참고했습니다.
- SLAM·Nav2 구성에는 [Hiwonder JetRover ROS 2 예제](https://github.com/Hiwonder/JetRover/tree/3011e4f05d8458ebb14be695aa7362cb86356789/src)를 참고했습니다. Hiwonder에서 가져온 부분에는 [MIT 라이선스](src/jetrover_navigation/LICENSE.Hiwonder)가 적용됩니다. Copyright (c) 2026 Hiwonder.
- 물체 탐지에는 [Ultralytics YOLO](https://github.com/ultralytics/ultralytics), 집기에는 [LeRobot](https://github.com/huggingface/lerobot)의 [SmolVLA](https://huggingface.co/lerobot/smolvla_base)를 사용합니다. 모델과 학습 데이터는 별도로 준비해야 합니다.
- 탐색에는 [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2/tree/11864e4ac6789dc81fd71bad51e43339c01deca2) 수정본을 포함합니다. [변경 내역](src/third_party/frontier_exploration_ros2/JETROVER_CHANGES.md)과 [Apache-2.0 라이선스](src/third_party/frontier_exploration_ros2/LICENSE)를 함께 제공합니다.

## 라이선스

이 프로젝트에서 직접 작성한 ROS 2 패키지 4개의 소스 코드와 설정 파일은 [GNU Affero General Public License v3.0](LICENSE)으로 배포합니다. SPDX 식별자는 `AGPL-3.0-only`입니다.

물체 탐지에 사용하는 [Ultralytics YOLO](https://www.ultralytics.com/license)는 별도로 설치합니다. Hiwonder 유래 부분에는 MIT 라이선스가, 포함된 Frontier 수정본에는 Apache-2.0이 적용됩니다. 시연 영상과 평가 그래프는 코드 라이선스 적용 대상에서 제외합니다.
