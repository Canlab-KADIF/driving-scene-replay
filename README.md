# driving-scene-replay

[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![ROS 1](https://img.shields.io/badge/ROS%201-Noetic-22314E.svg)](http://wiki.ros.org/noetic)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E.svg)](https://docs.ros.org)

자율주행 차량에서 취득된 데이터(센서, 차량 상태정보, 인지/판단/제어 결과 등)의 주행 Scene을 **KADIF 사업에서 연구/개발된 시뮬레이터(현실-가상정보 융합형 엣지기반 자율주행 시뮬레이션SW 기술개발, 제2021-0028호)에 그대로 재현**하는 브리지 노드입니다. 재생 중인 bag의 자차 상태와 인지된 주변 객체를 Subscribe, 대응하는 시뮬레이터 액터를 생성·이동·소멸시켜 실차 주행 상황을 가상 환경에 그대로 재현될 수 있도록하는 인터페이스 SW 입니다.

> **English** - An interface package that reproduces the driving scene contained in data acquired from an autonomous vehicle sensor data, vehicle state information, and perception, planning and control results inside the simulator researched and developed under the KADIF programme. It subscribes to the ego vehicle state and the perceived surrounding objects of the bag being played back, and spawns, moves and removes the corresponding simulator actors so that the on-road driving situation is reproduced faithfully in the virtual environment.

### 지원 ROS 버전

**ROS 1과 ROS 2를 모두 지원합니다.** ROS 관례대로 배포판별 브랜치로 나뉘어 있으며, 시뮬레이터 연동 로직·좌표 변환·파라미터 기본값은 양쪽이 동일합니다.

| 브랜치 | ROS | Ubuntu | Python | 빌드 |
|---|---|---|---|---|
| **`master`** | **ROS 2 Humble, Jazzy** | 22.04 / 24.04 | 3.10 / 3.12 | `colcon build` |
| **`noetic-devel`** | **ROS 1 Noetic** | 20.04 | 3.8 | `catkin_make` |

```bash
git checkout master         # ROS 2 Humble / Jazzy
git checkout noetic-devel   # ROS 1 Noetic
```

Noetic은 2025년 5월에 EOL이 되었지만, 기존 ROS 1을 쓰는 환경을 위해 계속 유지합니다. 새로 시작하는 환경이라면 `master`를 권장합니다.

`SimulatorClient`는 ROS 클라이언트 라이브러리를 전혀 import하지 않고 logger를 주입받으므로, 시뮬레이터 연동 코드 자체는 두 브랜치가 사실상 같습니다.

시뮬레이터가 먼저 실행되어 있어야 하고, `role_name`이 `hero`인 자차 액터가 이미 스폰되어 있어야 합니다. 이 브리지는 자차(ego vehicle)를 **이동시킬 뿐 생성하지 않습니다.**

---

## 목차

- [이 SW를 통해 제공하고자 하는 기능](#이-SW를-통해-제공하고자-하는-기능)
- [데이터 플랫폼 파이프라인 내 위치](#데이터-플랫폼-파이프라인-내-위치)
- [아키텍처](#아키텍처)
- [설치](#설치)
- [사용법](#사용법)
- [파라미터](#파라미터)
- [인터페이스](#인터페이스)
- [인용](#인용)
- [라이선스](#라이선스)
- [사사](#사사)

---

## 이 SW를 통해 제공하고자 하는 기능

실차에서 기록된 비정상 주행 상황을 **반복 재현**하려면, 그 장면을 시뮬레이터 안에 다시 객체를 생성해야 합니다. 그래야 아래와 같은 재현을 통한 검증이 가능합니다.

- 같은 상황을 여러 번 돌리며 **알고리즘 변경의 효과를 비교**
- 실차로는 위험해서 반복할 수 없는 상황을 **안전하게 재시험**
- 센서 구성이나 시점을 바꿔가며 **추가 데이터 생성**

문제는 기록에 있는 것이 "차량 모델"이 아니라 **위치·크기·속도를 가진 박스**라는 점입니다. 이 브리지는 그 박스에 가장 잘 맞는 시뮬레이터 액터를 선택 배치하고, 매 프레임 자세를 갱신해 기록된 장면을 따라가게 합니다.

## 아키텍처
<img src="docs/driving_data_replay_in_architecture.png" width="820">

상기 구조에서 앞 단계인 도로 이용자(차량, 보행자, 자전거 등)들을 끊김을 최소화하고 부드럽게 재현하기 위한 기술은 별도 저장소인 [driving-trajectory-repair](https://github.com/Canlab-KADIF/driving-trajectory-repair)에 있습니다. **앞 단계를 거친 bag을 쓰는 것을 권장합니다.** 원본 bag을 그대로 재생하면 트랙이 끊긴 지점에서 액터가 사라졌다 다른 곳에서 다시 나타나거나 끊김 현상이 지속될 수 있습니다.

본 SW에서 제공하는 부분은 상기 아키텍처에서 빨간색 dashed 박스에 해당하는 것이며, 시뮬레이터와의 연동을 위한 인터페이스입니다.

<img src="docs/architecture.png" width="600"
     alt="driving-scene-replay 모듈 구성: ros2 bag play → replay_driving_scene → SceneReplayNode → simulator_client → 시뮬레이터, 그리고 상태 변환 · 좌표 변환 · 모델 선택 지원 모듈">

| 모듈 | 책임 |
|---|---|
| `replay_driving_scene.py` | 실행 노드, `rclpy.spin` |
| `scene_replay_node.py` | rclpy 노드, 파라미터 선언, subscriber, timer 등의 기능 |
| `simulator_client.py` | 시뮬레이터 연결, 명령 큐잉, 배치 적용, 액터 ID 관리 |
| `coordinate_transform.py` | 좌표계 변환 |
| `blueprint_catalog.py` | 시뮬레이터에서의 액터 카테고리 및 association |
| `ego_state.py`, `object_state.py` | 자차 및 객체 형식 정의 |

## 설치

### 요구사항

| | Humble | Jazzy |
|---|---|---|
| Ubuntu | 22.04 | 24.04 |
| Python | 3.10 | 3.12 |

- KADIF 시뮬레이터 (맵 로드 + `role_name: hero` 자차 액터 스폰 상태)
- 비공개 메시지 패키지 `cyber_perception_msgs`, `control_msgs` (아래 [인터페이스](#인터페이스)의 필드 명세 참고)

### 빌드

```bash
pip3 install numpy pyproj
# 시뮬레이터 Python API는 시뮬레이터 배포본에 포함된 whl/egg를 설치합니다
pip3 install carla

git clone https://github.com/Canlab-KADIF/driving-scene-replay.git
cd driving-scene-replay

# 비공개 메시지 패키지를 src/ 아래에 함께 두어야 합니다
source /opt/ros/jazzy/setup.bash      # 또는 /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

ROS 1 Noetic 환경이면 `git checkout noetic-devel` 후 `catkin_make`를 쓰십시오. 기능과 파라미터는 동일합니다.

## 사용법

### 1. 시뮬레이터 준비

기록된 지역의 맵을 로드하고, `role_name`이 `hero`인 자차 액터를 스폰합니다.

### 2. 액터 모델 표 작성

[`config/replay.yaml`](src/driving_scene_replay/config/replay.yaml)의 `blueprint_size_table`을 사용하는 시뮬레이터의 모델로 채웁니다. 기본값은 예시일 뿐이므로, 배포본이 다르면 반드시 교체해야합니다.

### 3. 브리지 실행

```bash
ros2 launch driving_scene_replay driving_scene_replay.launch.py \
    simulator_host:=127.0.0.1
```

### 4. bag 재생

```bash
ros2 bag play recording_repaired
```

시뮬레이터에서 로깅된 주행 데이터가 재현되기 시작합니다.

### 토픽 이름이 다를 때

```bash
ros2 launch driving_scene_replay driving_scene_replay.launch.py \
    vehicle_state_topic:=/my/vehicle_state \
    obstacles_topic:=/my/obstacles
```

## 파라미터

전부 [`config/replay.yaml`](src/driving_scene_replay/config/replay.yaml)에 있으며 ROS 2 파라미터 파일이므로 `/**: ros__parameters:` 아래에 놓입니다.

> ⚠️ 빈 시퀀스를 `[]`로 적으면 안 됩니다. 원소 타입이 없어 파라미터가 `PARAMETER_NOT_SET`으로 들어오고 노드가 선언을 거부합니다. 값이 없으면 키를 아예 빼야합니다.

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
| Subscribe | `vehicle_state` → `/vehicle_state` | `control_msgs/msg/VehicleState` |
| Subscribe | `obstacles` → `/obstacles` | `cyber_perception_msgs/msg/PerceptionObstacles` |

출력은 시뮬레이터의 RPC로 연결합니다.

두 subscriber 모두 **best effort QoS**입니다. `ros2 bag play`는 기록된 프로파일로 재발행하는데, reliable 구독은 best effort 발행자와 매칭되지 않아 아무것도 받지 못하기 때문입니다.

### 의존 메시지 명세

두 메시지는 패키지에 포함하여 배포되지 않습니다. 아래는 이 SW에서 **실제로 읽는 필드**는 아래 메시지를 참고하여 직접 정의하여야 합니다. 재현하고자 하는 차량의 상태 정보(위치/자세 포함)와 객체 정보를 정의하여 해당 정보 중 필요한 부분을 반드시 맵핑하여 사용하는 것을 권장합니다.

**예시) `control_msgs/msg/VehicleState`** (사용처: [`ego_state.py`](src/driving_scene_replay/src/driving_scene_replay/ego_state.py))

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

> 현재 시뮬레이터에 반영되는 것은 **위치와 heading**입니다.

**예시) `cyber_perception_msgs/msg/PerceptionObstacles`** (사용처: [`object_state.py`](src/driving_scene_replay/src/driving_scene_replay/object_state.py))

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

## 인용

```bibtex
@software{keti_driving_scene_replay,
  title  = {driving-scene-replay: Replaying recorded driving scenes in a simulator},
  author = {{Korea Electronics Technology Institute}},
  year   = {2026},
  url    = {https://github.com/Canlab-KADIF/driving-scene-replay},
  note   = {Developed under IITP grant RS-2023-00232046}
}
```

## 라이선스

[Apache License 2.0](LICENSE). 제3자 고지는 [NOTICE](NOTICE)를 참고하십시오.

## 사사

본 연구는 과학기술정보통신부 및 정보통신기획평가원의 자율주행기술개발혁신사업의 지원을 받아 수행된 연구임 (RS-2023-00232046, 비정상 주행 데이터 전송을 통한 클라우드 기반 원인 분석 기술 개발).

This work was partly supported by Institute of Information & communications Technology Planning & Evaluation (IITP) grant funded by the Korea government(MSIT) (No.2023-00232046, Development of cloud-based cause analysis technology by transmission of abnormal driving data)
