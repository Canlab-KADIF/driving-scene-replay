# bag-to-sim-interface

[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![ROS 1](https://img.shields.io/badge/ROS%201-Noetic-22314E.svg)](http://wiki.ros.org/noetic)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E.svg)](https://docs.ros.org)

자율주행 차량에서 취득된 데이터(센서, 차량 상태정보, 인지/판단/제어 결과 등)의 주행 Scene을 **KADIF 사업에서 연구/개발된 시뮬레이터(현실-가상정보 융합형 엣지기반 자율주행 시뮬레이션SW 기술개발,제2021-0028호)에 그대로 재현**하는 브리지 노드입니다. 재생 중인 bag의 자차 상태와 인지된 주변 객체를 Subscribe, 대응하는 시뮬레이터 액터를 생성·이동·소멸시켜 실차 주행 상황을 가상 환경에 그대로 재현될 수 있도록하는 인터페이스 SW 입니다.

> **English** — An interface package that reproduces the driving scene contained
> in data acquired from an autonomous vehicle — sensor data, vehicle state
> information, and perception, planning and control results — inside the simulator
> researched and developed under the KADIF programme.
> It subscribes to the ego vehicle state and the perceived
> surrounding objects of the bag being played back, and spawns, moves and removes
> the corresponding simulator actors so that the on-road driving situation is
> reproduced faithfully in the virtual environment.

### 지원 ROS 버전

**ROS 1과 ROS 2를 모두 지원합니다.** ROS 관례대로 배포판별 브랜치로 나뉘어 있으며,
시뮬레이터 연동 로직·좌표 변환·파라미터 기본값은 양쪽이 동일합니다.

| 브랜치 | ROS | Ubuntu | Python | 빌드 | 문서 |
|---|---|---|---|---|---|
| **`master`** | **ROS 2 Humble, Jazzy** | 22.04 / 24.04 | 3.10 / 3.12 | `colcon build` | ← 지금 보고 계신 문서 |
| **`noetic-devel`** | **ROS 1 Noetic** | 20.04 | 3.8 | `catkin_make` | [noetic-devel README](https://github.com/keti-mobility/bag-to-sim-interface/blob/noetic-devel/README.md) |

```bash
git checkout master         # ROS 2 Humble / Jazzy
git checkout noetic-devel   # ROS 1 Noetic
```

Noetic은 2025년 5월에 EOL이 되었지만, 기존 ROS 1 자산을 쓰는 환경을 위해 계속
유지합니다. 새로 시작하는 환경이라면 `master`를 권합니다.

`SimulatorClient`는 ROS 클라이언트 라이브러리를 전혀 import하지 않고 logger를
주입받으므로, 시뮬레이터 연동 코드 자체는 두 브랜치가 사실상 같습니다.

시뮬레이터가 먼저 실행되어 있어야 하고, `role_name`이 `hero`인 자차 액터가 이미
스폰되어 있어야 합니다. 이 브리지는 자차를 **이동시킬 뿐 생성하지 않습니다.**

---

## 목차

- [이 도구가 푸는 문제](#이-도구가-푸는-문제)
- [파이프라인 내 위치](#파이프라인-내-위치)
- [아키텍처](#아키텍처)
- [동작 원리](#동작-원리)
- [설치](#설치)
- [사용법](#사용법)
- [파라미터](#파라미터)
- [인터페이스](#인터페이스)
- [제약사항 및 알려진 이슈](#제약사항-및-알려진-이슈)
- [인용](#인용)
- [라이선스](#라이선스)
- [사사](#사사)

---

## 이 도구가 푸는 문제

실차에서 기록된 비정상 주행 상황을 **반복 재현**하려면, 그 장면을 시뮬레이터 안에
다시 세워야 합니다. 그래야 다음이 가능해집니다.

- 같은 상황을 여러 번 돌리며 **알고리즘 변경의 효과를 비교**
- 실차로는 위험해서 반복할 수 없는 상황을 **안전하게 재시험**
- 센서 구성이나 시점을 바꿔가며 **추가 데이터 생성**

문제는 기록에 있는 것이 "차량 모델"이 아니라 **위치·크기·속도를 가진 박스**라는
점입니다. 이 브리지는 그 박스에 가장 잘 맞는 시뮬레이터 액터를 골라 배치하고,
매 프레임 자세를 갱신해 기록된 장면을 따라가게 합니다.

## 파이프라인 내 위치

```
 [실차 주행]
     │  트리거 발생 시 센서/인지/제어 데이터 동기 로깅
     ▼
 recording.bag ──────▶ ros-bag-modifier ──────▶ recording_repaired.bag
                       트랙 재식별 + 궤적 보간              │
                                                          │ ros2 bag play
                                                          ▼
                                              ★ bag-to-sim-interface
                                                          │
                                                          ▼
                                                  [시뮬레이터 재현 장면]
```

앞 단계는 별도 저장소인
[ros-bag-modifier](https://github.com/keti-mobility/ros-bag-modifier)에 있습니다.
**앞 단계를 거친 bag을 쓰는 것을 권장합니다.** 원본 bag을 그대로 재생하면 트랙이
끊긴 지점에서 액터가 사라졌다 다른 곳에서 다시 나타납니다.

## 아키텍처

```
                      ┌──────────────────────────────┐
  ros2 bag play ─────▶│ adc_to_sim.py                │
   /vehicle_state     │  rclpy 진입점, 노드 스핀        │
   /obstacles         └───────────────┬──────────────┘
                                      ▼
                      ┌──────────────────────────────┐
                      │ ros_bridge.RosBridge (Node)  │
                      │  구독 · 30 Hz 타이머 · 프레임 차분│
                      └───────┬──────────────┬───────┘
                              │              │
             ┌────────────────┘              └────────────┐
             ▼                                            ▼
   ┌──────────────────────┐              ┌────────────────────────────┐
   │ ego_state            │              │ simulator_client           │
   │ object_state         │              │  명령 큐 · 배치 적용 · 액터 관리│
   │  ROS 메시지 → 순수 객체 │              └────┬──────────────────┬────┘
   └──────────────────────┘                   ▼                  ▼
                                  ┌────────────────────┐ ┌──────────────────┐
                                  │ coordinate_transform│ │ blueprint_catalog│
                                  │  UTM → 시뮬레이터 좌표 │ │  박스 → 차량 모델   │
                                  └────────────────────┘ └──────────────────┘
                                                │
                                                ▼
                                          [KADIF 시뮬레이터]
```

| 모듈 | 책임 |
|---|---|
| `adc_to_sim.py` | 노드 진입점, `rclpy.spin` |
| `ros_bridge.py` | rclpy 노드, 파라미터 선언, 구독, 타이머, 프레임 간 차분 |
| `simulator_client.py` | 시뮬레이터 연결, 명령 큐잉, 배치 적용, 액터 ID 관리 |
| `coordinate_transform.py` | 기록 좌표계 → 시뮬레이터 좌표계 |
| `blueprint_catalog.py` | 측정된 바운딩박스에 가장 가까운 액터 모델 선택 |
| `ego_state.py`, `object_state.py` | ROS 메시지 → 프레임워크 무관 객체 |

## 동작 원리

### 좌표 변환

기록은 투영 좌표계(기본 UTM 52N, EPSG:32652)에 있고, 시뮬레이터는 로드된 맵이
선언한 지리 원점 기준의 지역 미터 좌표계를 씁니다.

```
UTM (EPSG:32652)
      │  pyproj Transformer
      ▼
Transverse Mercator, 원점 = 시뮬레이터 맵의 (0,0) 지리좌표
      │  y ← −y,  yaw ← −yaw     (시뮬레이터는 좌수 좌표계)
      ▼
시뮬레이터 world 좌표
```

**투영 파라미터는 시뮬레이터에 물어봐서 결정합니다.** 맵을 바꿔도 브리지 설정을
고칠 필요가 없습니다.

높이는 기록에 신뢰할 값이 없어, 변환된 (x, y)에서 **가장 가까운 차선의 노면 높이**로
스냅합니다. 탐침 시작 높이는 자차 기준 상대값으로 파라미터화되어 있습니다.

### 액터 모델 선택

인지는 차종이 아니라 박스를 줍니다. 설정에 기재된 `blueprint_size_table`
(모델 ID → `[길이, 폭, 높이]`)에서 **3차원 평균제곱오차가 최소인 모델**을 고릅니다.

```
error = mean( (reference_size − measured_size)² )
```

이 표는 시뮬레이터 배포본에 속한 정보이므로 소스가 아니라 설정 파일에 둡니다.
연결된 시뮬레이터가 제공하지 않는 ID는 경고와 함께 무시되므로, 하나의 설정 파일로
여러 배포본을 쓸 수 있습니다. 각 모델의 실측값은 아래로 얻습니다.

```python
extent = actor.bounding_box.extent
length, width, height = extent.x * 2, extent.y * 2, extent.z * 2
```

### 프레임 루프

`update_rate_hz`(기본 30 Hz) 타이머마다:

1. 최신 자차 상태를 시뮬레이터 자세로 변환해 **자차 이동 명령**을 큐에 넣음
2. 인지 객체 중 `VEHICLE`·`PEDESTRIAN`만 골라
   - 이미 스폰됨 → **이동 명령** (보행자는 걷기 애니메이션을 위해 속력도 함께 전달)
   - 처음 봄 → **생성 명령**
3. 시뮬레이터에는 있는데 이번 프레임 인지에 없는 객체 → **소멸 명령**
4. 전부 모아 `apply_batch_sync`로 **한 번에 전송**

배치로 묶는 이유는 명령마다 왕복 지연이 붙으면 장면이 기록보다 뒤처지기 때문입니다.

생성된 액터는 물리를 끕니다(`set_simulate_physics(False)`). 물리가 켜져 있으면
매 프레임 강제로 쓰는 자세와 충돌합니다.

### 종료

`Ctrl-C` 또는 노드 종료 시, 이 브리지가 생성한 액터를 전부 제거합니다.
자차 액터는 브리지가 만든 것이 아니므로 건드리지 않습니다.

## 설치

### 요구사항

| | Humble | Jazzy |
|---|---|---|
| Ubuntu | 22.04 | 24.04 |
| Python | 3.10 | 3.12 |

- KADIF 시뮬레이터 (맵 로드 + `role_name: hero` 자차 액터 스폰 상태)
- 비공개 메시지 패키지 (위 [실행 전제조건](#-먼저-읽어주세요--실행-전제조건) 참고)

### 빌드

```bash
pip3 install numpy pyproj
# 시뮬레이터 Python API는 시뮬레이터 배포본에 포함된 whl/egg를 설치합니다
pip3 install carla

git clone https://github.com/keti-mobility/bag-to-sim-interface.git
cd bag-to-sim-interface

# 비공개 메시지 패키지를 src/ 아래에 함께 두어야 합니다
source /opt/ros/jazzy/setup.bash      # 또는 /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

ROS 1 Noetic 환경이면 `git checkout noetic-devel` 후 `catkin_make`를 쓰십시오.
기능과 파라미터는 동일합니다.

## 사용법

### 1. 시뮬레이터 준비

기록된 지역의 맵을 로드하고, `role_name`이 `hero`인 자차 액터를 스폰합니다.

### 2. 액터 모델 표 작성

[`config/bridge.yaml`](src/bag_to_sim_bridge/config/bridge.yaml)의
`blueprint_size_table`을 사용하는 시뮬레이터의 모델로 채웁니다. 기본값은 예시일
뿐이므로, 배포본이 다르면 반드시 교체하십시오.

### 3. 브리지 실행

```bash
ros2 launch bag_to_sim_bridge bag_to_sim_bridge.launch.py \
    simulator_host:=127.0.0.1
```

### 4. bag 재생

```bash
ros2 bag play recording_repaired
```

시뮬레이터 장면이 기록을 따라가기 시작합니다.

### 토픽 이름이 다를 때

```bash
ros2 launch bag_to_sim_bridge bag_to_sim_bridge.launch.py \
    vehicle_state_topic:=/my/vehicle_state \
    obstacles_topic:=/my/obstacles
```

## 파라미터

전부 [`config/bridge.yaml`](src/bag_to_sim_bridge/config/bridge.yaml)에 있으며
ROS 2 파라미터 파일이므로 `/**: ros__parameters:` 아래에 놓입니다.

> ⚠️ 빈 시퀀스를 `[]`로 적으면 안 됩니다. 원소 타입이 없어 파라미터가
> `PARAMETER_NOT_SET`으로 들어오고 노드가 선언을 거부합니다. 값이 없으면 키를
> 아예 빼십시오.

### 시뮬레이터 연결

| 파라미터 | 기본값 | 의미 |
|---|---|---|
| `simulator_host` | `127.0.0.1` | 시뮬레이터 주소 |
| `simulator_port` | `2000` | 시뮬레이터 포트 |
| `connect_timeout_s` | `5.0` | 연결 타임아웃 (초) |
| `update_rate_hz` | `30.0` | 시뮬레이터에 장면을 밀어 넣는 주기 |
| `ego_role_names` | `["hero"]` | 자차 액터를 식별하는 `role_name` |

### 좌표

| 파라미터 | 기본값 | 의미 |
|---|---|---|
| `source_epsg` | `32652` | 기록 좌표계의 EPSG 코드. 32652 = UTM 52N |
| `ego_longitudinal_offset_m` | `1.0` | 기록 측위 기준점 → 시뮬레이터 액터 원점까지 heading 방향 거리. 두 기준점이 일치하면 `0.0` |
| `object_ground_probe_height_m` | `3.0` | 객체 노면 탐침 시작 높이 (자차 기준 상대) |
| `ego_ground_probe_height_m` | `1.0` | 자차 노면 탐침 시작 높이 |

### 액터 모델

| 파라미터 | 기본값 | 의미 |
|---|---|---|
| `blueprint_sizes.<모델 ID>` | 예시 3종 | 모델 ID → `[길이, 폭, 높이]` (m). **배포본에 맞게 교체할 것** |
| `excluded_vehicle_blueprints` | `[]` | 주변 차량으로 스폰하지 않을 모델 ID 부분문자열 (보통 자차 전용 모델) |
| `excluded_pedestrian_blueprints` | `[]` | 스폰하지 않을 보행자 모델 |

## 인터페이스

### 토픽

| 방향 | 토픽 (기본 리맵) | 타입 |
|---|---|---|
| 구독 | `vehicle_state` → `/vehicle_state` | `control_msgs/msg/VehicleState` |
| 구독 | `obstacles` → `/obstacles` | `cyber_perception_msgs/msg/PerceptionObstacles` |

ROS 토픽으로 발행하는 것은 없습니다. 출력은 시뮬레이터의 RPC로 나갑니다.

두 구독 모두 **best effort QoS**입니다. `ros2 bag play`는 기록된 프로파일로
재발행하는데, reliable 구독은 best effort 발행자와 매칭되지 않아 아무것도 받지
못하기 때문입니다.

### 의존 메시지 명세

두 메시지 패키지 모두 공개 배포되지 않습니다. 아래는 이 브리지가 **실제로 읽는
필드**로, 동등한 메시지를 직접 정의할 때의 명세입니다.

**`control_msgs/msg/VehicleState`** (사용처: [`ego_state.py`](src/bag_to_sim_bridge/src/bag_to_sim_bridge/ego_state.py))

| 필드 | 타입 | 의미 |
|---|---|---|
| `x_utm` | `float64` | 자차 UTM easting (m) |
| `y_utm` | `float64` | 자차 UTM northing (m) |
| `heading_utm` | `float64` | 자차 heading (rad), +x축 기준 반시계 |
| `v_ego` | `float64` | 종방향 속도 (m/s) |
| `a_x` | `float64` | 종방향 가속도 (m/s²) |
| `gas_pedal_percentage` | `float64` | 가속 페달 (%) |
| `brake_pedal_percentage` | `float64` | 브레이크 페달 (%) |
| `gear_sel` | `uint8` | 변속단 |

> 현재 시뮬레이터에 반영되는 것은 **위치와 heading뿐**입니다. 속도·페달·변속단은
> 객체에 보관만 되고 액터 제어에는 쓰이지 않습니다.

**`cyber_perception_msgs/msg/PerceptionObstacles`** (사용처: [`object_state.py`](src/bag_to_sim_bridge/src/bag_to_sim_bridge/object_state.py))

| 필드 | 타입 | 의미 |
|---|---|---|
| `perception_obstacle` | `PerceptionObstacle[]` | 이 프레임의 객체 목록 |

**`PerceptionObstacle`**

| 필드 | 타입 | 의미 |
|---|---|---|
| `id` | `int32` | 트랙 ID. 액터 대응 관계의 키 |
| `position` | `geometry_msgs/Point` | 지도 좌표계 위치 (m) |
| `theta` | `float64` | heading (rad) |
| `velocity` | `geometry_msgs/Point` | 속도 (m/s). 보행자 걷기 속력에 사용 |
| `acceleration` | `geometry_msgs/Point` | 가속도 (m/s²). 보관만 함 |
| `length`, `width`, `height` | `float64` | 바운딩박스 (m). **모델 선택에 사용** |
| `type` | `ObstacleType` | 객체 종류 |

**`ObstacleType`**

| 값 | 상수 | 이 브리지에서의 취급 |
|---|---|---|
| 0–2 | `UNKNOWN`, `UNKNOWN_MOVABLE`, `UNKNOWN_UNMOVABLE` | 무시 (렌더링 안 함) |
| 3 | `PEDESTRIAN` | walker 액터로 스폰 |
| 4 | `BICYCLE` | 무시 (렌더링 안 함) |
| 5 | `VEHICLE` | vehicle 액터로 스폰 |

## 제약사항 및 알려진 이슈

**빌드·실행**

- **비공개 의존성**: 위 명세로 메시지를 재정의하면 동작하지만, 그대로 clone해서는
  빌드되지 않습니다. 향후 최소 msgs 패키지 동봉을 검토 중입니다.
- **ROS 2 포팅은 실제 시뮬레이터로 재검증되지 않았습니다.** 파라미터 로딩·구독·
  타이머 구성은 Jazzy에서 확인했지만, 시뮬레이터에 붙여 장면을 재현한 회귀
  시험은 아직 하지 않았습니다. 실차 데이터로 검증된 결과가 필요하면
  `noetic-devel`(ROS 1) 브랜치를 쓰십시오.
- **두 브랜치는 별도로 관리됩니다.** 로직 수정은 양쪽에 반영해야 하며, 현재는
  수동으로 합니다.
- **시뮬레이터 에셋은 이 저장소에 포함되지 않습니다.** 설정의 모델 ID는 대상
  배포본의 에셋을 가리키는 참조일 뿐이며, 해당 에셋은 Apache-2.0 적용 대상이
  아닙니다 ([NOTICE](NOTICE) 참고).

**재현 정확도**

- **높이를 재현하지 않습니다.** 기록에 신뢰할 z가 없어 노면으로 스냅하므로,
  고가도로·지하차도처럼 같은 (x, y)에 여러 층이 겹치는 구간에서는 잘못된 층에
  배치될 수 있습니다.
- **roll·pitch를 재현하지 않습니다.** 액터는 항상 수평으로 놓입니다. 경사로에서
  차체 기울기가 실제와 다릅니다.
- **자전거를 렌더링하지 않습니다.** `BICYCLE` 타입은 현재 건너뜁니다.
- **액터 모델은 근사입니다.** 실제 차종이 아니라 크기가 가장 가까운 모델이므로,
  외형이 원본과 다릅니다. 카메라 센서 시뮬레이션의 학습 데이터로 쓸 때 유의하십시오.
- **차량 색상은 매번 무작위입니다.** 같은 bag을 두 번 재생하면 색이 달라집니다.
- **신호등 상태를 재현하지 않습니다.** 이전 구현에 흔적이 있었으나 동작하지 않아
  제거했습니다.

**동기화**

- 브리지는 `ros2 bag play`의 재생 속도를 제어하지 않습니다. 재생이 느려지면 장면도
  같이 느려지지만, 재생 속도를 크게 올리면 브리지 루프가 따라가지 못할 수 있습니다.
- 시뮬레이터는 가변 시간 스텝(`fixed_delta_seconds = 0.0`)으로 설정됩니다.
  동기 모드로 결정론적 재현이 필요하면 별도 작업이 필요합니다.

**테스트**

- 단위 테스트가 없습니다. CI는 린트와 전 모듈 바이트컴파일까지만 검사합니다.
  좌표 변환과 액터 모델 선택은 순수 함수라 시뮬레이터 없이 검증할 수 있으므로,
  후속 작업으로 계획되어 있습니다.

## 인용

```bibtex
@software{keti_bag_to_sim_interface,
  title  = {bag-to-sim-interface: Replaying recorded driving scenes in a simulator},
  author = {{Korea Electronics Technology Institute}},
  year   = {2026},
  url    = {https://github.com/keti-mobility/bag-to-sim-interface},
  note   = {Developed under IITP grant RS-2023-00232046}
}
```

## 라이선스

[Apache License 2.0](LICENSE). 제3자 고지는 [NOTICE](NOTICE)를 참고하십시오.

## 사사

본 연구는 과학기술정보통신부 및 정보통신기획평가원의 자율주행기술개발혁신사업의
지원을 받아 수행된 연구임 (RS-2023-00232046, 비정상 주행 데이터 전송을 통한
클라우드 기반 원인 분석 기술 개발).

This work was supported by the Institute of Information & Communications
Technology Planning & Evaluation (IITP) grant funded by the Korea government
(MSIT) (No. RS-2023-00232046, Development of Cloud-based Cause Analysis
Technology via Abnormal Driving Data Transmission).
