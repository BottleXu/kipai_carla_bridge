# 게스트 모드 (실행 중인 서버에 차량 추가)

다른 사람이 `kiapi_carla_bridge`로 이미 쓰고 있는 CARLA 0.10.0 서버에, 내 차량을 하나 더 띄워
같은 시뮬레이션에 참여하는 방법입니다. 브리지 코드는 같고, config와 launch만 다릅니다.

- [동작 방식](#동작-방식)
- [준비](#준비)
- [실행](#실행)
- [규칙](#규칙)
- [ROS 쪽 설정](#ros-쪽-설정)
- [제약](#제약)
- [문제 해결](#문제-해결)

## 동작 방식

서버에서 tick을 진행하는 브리지를 호스트, 나중에 붙는 브리지를 게스트라고 부릅니다.

| | 호스트 | 게스트 |
|---|---|---|
| launch | `kiapi_carla_bridge.launch.xml` | `kiapi_carla_bridge.launch.xml operation_mode:=guest` |
| config | `010/mkz/wifi.yaml` 등 | `010/mkz/wifi_guest.yaml` |
| `mode.operation` | `own`: 동기 모드로 바꾸고 `world.tick()` 진행 | `guest`: `wait_for_tick()`으로 호스트의 tick을 따라감 |
| 맵, `fixed_delta_seconds` | 정함 | 무시 (호스트 값을 따름) |
| 차량, 센서 | `ego_vehicle`을 스폰 | 자기 차량(`guest_vehicle`)과 센서를 스폰 |
| NPC 트래픽, 트래킹 카메라 | 담당 | 쓰지 않음 |
| 종료 시 | 서버를 비동기 모드로 되돌리고 자기 액터 제거 | 자기 차량과 센서만 제거 |

```mermaid
flowchart LR
  hostBridge["host bridge (operation own)"] -->|"tick, apply_control"| server["CARLA 0.10.0 server"]
  server -->|"tick, snapshot, sensors"| guestBridge["guest bridge (operation guest)"]
  guestBridge -->|"apply_control (own vehicle)"| server
  server -->|"snapshot, sensors"| hostBridge
```

CARLA 서버에서 게스트 차량의 `role_name`은 `guest_vehicle`입니다. 호스트 차량 `ego_vehicle`과
구분하기 위한 이름입니다.

게스트의 ROS 토픽(`/carla/ego_vehicle/...`), ego pose TF(`map -> ego_vehicle`), 센서 프레임
(`ego_vehicle/<sensor>`), 제어 토픽(`/carla/ego_vehicle/vehicle_control_cmd`)은 호스트와 같은
`ego_vehicle` 이름을 씁니다. 게스트는 호스트와 다른 `ROS_DOMAIN_ID`에서 실행하므로 토픽 이름이
같아도 겹치지 않습니다([ROS_DOMAIN_ID](#ros_domain_id)).

`operation_mode:=guest`이면 launch가 `_guest` config를 고르고, config와 launch 인자에 상관없이
`mode.operation: guest`, `num_vehicles: 0`, `num_walkers: 0`을 강제합니다. 그래서 config를 잘못 골라도
호스트의 tick, 서버 설정, 맵, NPC를 건드리지 않습니다. `params_file:=`로 게스트 config를 직접 줄 때도
`operation_mode:=guest`를 함께 줍니다.

`mode.transform`은 게스트와 독립입니다. `transform_mode:=subscribe`를 주면 게스트 차량이 외부 pose
(Autoware 또는 teleop)를 따라 움직이며 센서를 발행합니다([README Running modes](../README.md#3-running-modes)).

## 준비

- 호스트 브리지가 서버에서 동기 모드로 실행 중이어야 합니다. 로그에 `mode: operation own, ...; own tick, ...`이
  나온 상태입니다.
- 게스트 PC에 서버와 같은 0.10.0 Python 클라이언트가 설치되어 있어야 합니다
  ([Python 클라이언트 교체](carla_010.md#python-클라이언트-교체) 참고).
- 게스트 PC에서 서버의 TCP 2000(RPC)과 2001(센서 스트리밍)에 접근할 수 있어야 합니다. Traffic
  Manager 포트(8000)는 쓰지 않습니다.
- 서버 IP는 `carla_net_check_010`으로 미리 점검할 수 있습니다([네트워크 점검](network_check.md)).

## 실행

```bash
# 기본: 010/mkz/wifi_guest.yaml, role_name guest_vehicle
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml \
  operation_mode:=guest vehicle:=mkz network:=wifi host:=192.168.13.7

# 이름과 스폰 위치 지정
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml \
  operation_mode:=guest vehicle:=mkz network:=wifi host:=192.168.13.7 \
  role_name:=guest_vehicle spawn_point_index:=20

# 제어 없이 센서와 상태만 받기
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml \
  operation_mode:=guest vehicle:=mkz network:=wifi enable_control:=false
```

정상이면 다음과 비슷한 로그가 나옵니다.

```
mode: operation guest, transform publish direct; passive tick, own vehicle, world synchronous
spawned ego vehicle 'guest_vehicle' vehicle.lincoln.mkz (id ...)
ROS topics /carla/ego_vehicle/..., TF frames 'ego_vehicle'; CARLA role_name 'guest_vehicle'
sensor rgb_front (sensor.camera.rgb) -> /carla/ego_vehicle/rgb_front
```

`mode`가 `world asynchronous`이면 호스트 브리지가 실행 중이 아닙니다. 이 상태로도 동작은 하지만
서버가 자기 속도로 진행하므로, 호스트를 먼저 띄우고 게스트를 다시 시작하세요.

### Launch 인자 (`operation_mode:=guest`일 때)

| 인자 | 기본값 | 설명 |
|---|---|---|
| `version`, `network`, `vehicle` | `010`, `wifi`, `mkz` | config `config/010/<vehicle>/<network>_guest.yaml`을 고름. 지금은 `mkz/wifi_guest.yaml`만 있음 |
| `params_file` | | 파라미터 파일 전체 경로 (위 인자로 정한 config보다 우선) |
| `namespace` | `guest` | 노드의 ROS namespace(`/guest/carla_simple_bridge`). 같은 ROS 도메인의 게스트끼리 달라야 함. 토픽(`/carla/<role>/...`, `/clock`, `/tf`)은 옮겨지지 않음 |
| `host` | config | CARLA 서버 IP |
| `port` | config | RPC 포트 (스트리밍은 `port + 1`) |
| `role_name` | config (`guest_vehicle`) | CARLA 서버에서 게스트 차량의 role_name. 서버 안에서 고유해야 함. ROS 토픽과 TF 프레임은 `ego_vehicle`을 씀 |
| `spawn_point_index` | config (`16`) | 맵 spawn point 번호. 점유되어 있으면 다음 빈 지점 사용 |
| `enable_control` | config | `vehicle_control_cmd`를 CARLA에 적용 |
| `transform_mode` | config (`publish`) | `publish`, `subscribe`, `none`. [README Running modes](../README.md#3-running-modes) |
| `publish_mode` | config (`direct`) | ego pose TF 방식, [로컬라이제이션 모드](localization_modes.md) 참고 |
| `subscribe_source`, `vehicle_id` | config (`autoware`, `1`) | `transform_mode:=subscribe`의 pose 소스와 teleop 차량 |
| `tracking_camera` | `false` | 서버의 spectator를 게스트 차량에 맞춤. [규칙](#규칙) 참고 |

`town`, `num_vehicles`, `num_walkers`는 받더라도 게스트에서는 무시되거나 강제값으로
덮어써집니다. 기본값이 config인 인자는 [README Usage](../README.md#4-usage-with-running-modes)와
같이, 주지 않으면 config 값을 그대로 씁니다. 센서 구성, `vehicle_filter`, `spawn_point` 등을 바꾸려면
`mkz/wifi_guest.yaml`을 복사해 `params_file:=`로 지정하세요.

### 게스트가 둘 이상일 때

게스트마다 `role_name`과 `spawn_point_index`를 다르게 줍니다. 게스트의 토픽은 모두
`/carla/ego_vehicle/...`이므로 게스트마다 다른 `ROS_DOMAIN_ID`를 씁니다. 노드 이름은
`namespace`로 구분합니다.

```bash
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml operation_mode:=guest vehicle:=mkz role_name:=guest_1 spawn_point_index:=16 namespace:=guest_1
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml operation_mode:=guest vehicle:=mkz role_name:=guest_2 spawn_point_index:=20 namespace:=guest_2
```

## 규칙

- 호스트를 먼저 시작하고, 마지막에 종료합니다. 호스트가 끝나면 서버가 비동기 모드로 돌아갑니다.
- `role_name`은 서버 안에서 고유해야 합니다. 호스트와 같은 `ego_vehicle`을 쓰면 토픽이 섞이고,
  호스트의 트래킹 카메라가 가장 최근에 생긴 `ego_vehicle`인 게스트 차량을 따라갑니다.
- 게스트에서는 반드시 `operation_mode:=guest`를 줍니다. 빠뜨리면 config의 `mode.operation own`으로 두 번째
  tick 주체가 생겨 시뮬레이션이 두 배로 빨라지고, 맵을 다시 로드하면 호스트 차량이 사라집니다.
- 트래킹 카메라는 서버의 spectator가 하나뿐이므로 게스트에서 띄우지 않습니다(`operation_mode:=guest`이면
  `tracking_camera` 기본값이 `false`). 필요하면 호스트와 합의한 뒤 `tracking_camera:=true`를 줍니다.

## ROS 쪽 설정

### ROS_DOMAIN_ID

게스트의 토픽은 `/carla/ego_vehicle/...`이므로, 호스트와 게스트가 같은 네트워크의 같은
`ROS_DOMAIN_ID`를 쓰면 토픽이 겹칩니다. 게스트는 호스트와 다른 `ROS_DOMAIN_ID`를 씁니다.
같은 도메인을 쓰면 다음도 겹칩니다.

- `/clock`: 두 브리지가 같은 시뮬레이션 시간을 각각 발행합니다.
- `/tf`, `/tf_static`: 프레임 이름은 다르지만 같은 토픽에 섞입니다.
- Autoware를 각자 실행하면 `/control/*`, `/localization/*` 등 모든 Autoware 토픽이 충돌합니다.

PC가 다르면 게스트 쪽에서 다른 도메인을 쓰세요.

```bash
export ROS_DOMAIN_ID=42   # 호스트와 다른 값 (0-101)
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml operation_mode:=guest vehicle:=mkz host:=192.168.13.7
```

도메인을 나누면 `namespace`가 호스트와 같아도 문제가 없습니다.

### Autoware

`carla_v0_10_0_lincoln_mkz_vehicle_launch`의 `vehicle_interface.launch.xml`과
`carla_v0_10_0_lincoln_mkz_sensor_kit_launch`의 `sensing.launch.xml`은 브리지 토픽 접두어를
`carla_topic_prefix` 인자(기본 `/carla/ego_vehicle`)로 받습니다. 게스트도 `/carla/ego_vehicle/...`로
발행하므로 이 기본값을 그대로 씁니다.

```bash
ros2 launch autoware_launch autoware_carla_v0_10_0.launch.xml
```

브리지의 센서 프레임 이름도 `ego_vehicle/...`입니다. 게스트 config는 호스트와 같은 차량
(`vehicle.lincoln.mkz`)과 센서 이름(`rgb_front`, `lidar`, `imu`, `gnss`)을 쓰므로 MKZ용 Autoware 설정을
그대로 씁니다.

## 제약

- **제어 지연**: 호스트는 tick 직전에 제어를 적용하지만, 게스트는 tick을 받은 뒤 발행을 마치고
  적용합니다. 그 사이 호스트가 다음 tick을 진행하면 게스트의 명령은 한 프레임 늦게 반영됩니다.
- **`wait_for_command` 불가**: 게스트는 tick을 붙잡을 수 없으므로 컨트롤러와 lock-step으로 맞출 수
  없습니다.
- **시뮬레이션 속도**: 호스트가 정합니다. 호스트는 게스트를 기다리지 않으므로, 게스트의 처리나
  네트워크가 느리면 게스트의 odometry와 TF는 일부 프레임을 건너뜁니다. 센서 데이터는 받은 순서대로
  모두 발행됩니다.
- **서버 부하**: 게스트 센서만큼 서버의 렌더링 부하와 서버 쪽 네트워크 사용량이 늘어 호스트도 느려질 수
  있습니다. 대역폭이 부족하면 게스트 config의 센서를 줄이세요([네트워크 점검](network_check.md)).
- **맵 재로드, 차량 제거**: 호스트가 맵을 다시 로드하거나 다른 클라이언트가 게스트 차량을 지우면 게스트는
  `ego vehicle was destroyed by another client`로 종료됩니다. 게스트를 다시 시작하세요.
- **호스트 종료**: 서버가 비동기 모드로 돌아가고, 게스트는 서버 자체 속도의 tick을 따라갑니다. 게스트는
  시작할 때의 동기 모드 기준으로 센서를 기다리므로 경고가 늘 수 있습니다. 호스트를 다시 띄우면 게스트도
  다시 시작하세요.

## 문제 해결

| 증상 | 원인과 조치 |
|---|---|
| `CARLA error: time-out of ... while waiting for the simulator` 반복 | 서버가 동기 모드인데 tick을 진행하는 호스트가 없습니다(호스트가 비정상 종료되면 동기 모드가 남음). 호스트 브리지를 실행하세요 |
| `a vehicle with role_name '...' already exists` | 같은 `role_name`의 차량이 서버에 있습니다. 다른 `role_name`을 쓰거나, 이전 게스트가 남긴 차량이면 그 게스트를 정상 종료하세요 |
| `failed to spawn the ego vehicle (spawn point occupied?)` | 맵의 모든 spawn point가 막혔습니다. `spawn_point`로 빈 위치를 직접 지정하세요 |
| `installed carla Python client is 0.9.x` | 0.10.0 클라이언트를 설치하세요([Python 클라이언트 교체](carla_010.md#python-클라이언트-교체)) |
| `<sensor>: no data for frame ...` 반복 | 센서 데이터가 `sensor_timeout` 안에 오지 않습니다. 네트워크 대역폭을 점검하고 센서를 줄이세요 |
