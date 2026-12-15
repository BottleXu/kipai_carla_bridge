# kiapi_carla_bridge

원격 CARLA 1.0 / 0.10.0(UE5) 또는 0.9.16 서버용 최소 ROS 2 Humble 브리지입니다. launch 인자
`version`(기본값 `010`)으로 UE5 코드 경로를 고릅니다. [CARLA 0.10.0 / 1.0](#carla-0100--10) 참고.

하나의 Python 노드가 다음을 수행합니다.

1. CARLA 데이터 수신: ego 차량 상태(world snapshot)와 센서 데이터(`sensor.listen`)
2. ROS 메시지 발행: `/clock`, odometry, 차량 상태, TF, `sensor_msgs`
3. 차량 명령 구독: raw 제어 명령(`carla_msgs/CarlaEgoVehicleControl`)
4. CARLA에 명령 적용: `vehicle.apply_control` + `world.tick`

기본 동작에서 노드는 맵을 로드하고, ego 차량과 센서를 스폰하며, 동기(synchronous) 모드에서 tick을
직접 진행합니다. 따라서 발행되는 모든 메시지는 같은 시뮬레이션 프레임에 속합니다. 선택 기능인 NPC
트래픽은 `generate_traffic.py`를, 키보드 teleop 노드는 `manual_control.py`를 대체합니다.

```mermaid
flowchart LR
  carla["CARLA server"] -->|"snapshot, sensor stream"| bridge["carla_simple_bridge_node"]
  bridge -->|"/clock, odometry, TF, sensors"| ros["ROS 2 consumers"]
  ros -->|"vehicle_control_cmd"| bridge
  bridge -->|"apply_control, tick"| carla
```

## 문서

| 문서 | 내용 |
|---|---|
| [config 설정](docs/config.md) | config 파일 위치와 이름, launch에서 고르기, 전체 파라미터, 센서 설정 |
| [로컬라이제이션 모드](docs/localization_modes.md) | `mode.publish.select` 6개 모드와 `mode.transform none`의 차이, TF 트리, 좌표 변환, 모드 고르기 |
| [accel/brake map 설정](docs/accel_brake_map.md) | `carla_accel_map_010`으로 측정하고 Autoware에 반영하기 |
| [네트워크 점검](docs/network_check.md) | `carla_net_check`, config별 속도 추정, 대역폭 가이드 |
| [게스트 모드](docs/guest_mode.md) | 다른 브리지가 실행 중인 서버에 내 차량을 추가 (0.10.0) |

## 요구 사항

| 항목 | 빌드 | 실행 |
|---|---|---|
| ROS 2 Humble (Ubuntu 22.04, Python 3.10) | 필요 | 필요 |
| `carla_msgs`, `carla_common` (같은 워크스페이스의 `ros-bridge`) (https://github.com/carla-simulator/ros-carla-msgs) | 필요 | 필요 |
| `python3-numpy`, `python3-transforms3d`, `python3-pyproj`, `python3-yaml` | | 필요 |
| `autoware_perception_msgs`, `autoware_planning_msgs` ([Autoware 표시](#autoware-표시)만) | | 필요 |
| 서버와 같은 버전의 `carla` Python 클라이언트 (1.0 / 0.10.0은 wheel 파일) | | 필요 |
| 서버로의 네트워크: TCP `port`(RPC, 2000), `port + 1`(센서 스트리밍, 2001), NPC 사용 시 `tm_port`(8000) | | 필요 |
| GStreamer(`python3-gi`, `gstreamer1.0-plugins-base/good/bad/ugly`, `gstreamer1.0-libav`, `gstreamer1.0-rtsp`)와 MediaMTX ([RTSP 송출](#rtsp-송출과-원격-수신-0100--10)만) | | 필요 |

빌드는 `carla` 모듈을 import하지 않으므로 클라이언트 없이도 됩니다. 하지만 **브리지를 실행하려면
서버와 같은 버전의 `carla` 클라이언트가 반드시 설치돼 있어야 합니다.** 1.0 / 0.10.0 클라이언트는 PyPI에
없어서 wheel 파일로 설치하므로, UE5 서버를 쓰려면 실행 전에 wheel이 있어야 합니다(빌드 5단계).

## 빌드

### 새 PC

1. ROS 2 Humble과 빌드 도구를 설치합니다.

   ```bash
   sudo apt install ros-humble-desktop python3-colcon-common-extensions python3-rosdep
   ```

2. 워크스페이스에 `ros-bridge`와 이 패키지를 둡니다. 이 패키지는 다른 PC의 `src/kiapi_carla_bridge`를
   통째로 복사합니다. `build/`, `install/`은 절대 경로 symlink가 들어 있어 다른 PC에서는 깨지므로 복사하지
   않습니다.

   ```bash
   mkdir -p ~/3rdparty/carla/carla_ws/src && cd ~/3rdparty/carla/carla_ws/src
   git clone https://github.com/carla-simulator/ros-bridge.git
   # kiapi_carla_bridge/ 복사 (scp, rsync 등)
   ```

3. 의존성을 설치합니다. Python 의존성(`pyproj`, `transforms3d` 등)도 apt로 설치됩니다.

   ```bash
   cd ~/3rdparty/carla/carla_ws
   source /opt/ros/humble/setup.bash
   sudo rosdep init 2>/dev/null; rosdep update
   rosdep install --from-paths src/kiapi_carla_bridge src/ros-bridge/carla_msgs src/ros-bridge/carla_common \
     --ignore-src -y
   ```

4. 빌드합니다. `--packages-up-to`는 `carla_msgs`, `carla_common`, `kiapi_carla_bridge`만 빌드합니다.
   `ros-bridge` 전체(`rviz_carla_plugin`, `pcl_recorder` 등)는 Humble에서 추가 의존성이 필요하거나 빌드가
   실패할 수 있습니다.

   ```bash
   colcon build --symlink-install --packages-up-to kiapi_carla_bridge
   source install/setup.bash
   ros2 pkg executables kiapi_carla_bridge   # 실행 파일 13개
   ```

5. 브리지를 실행하려면 carla 클라이언트가 필요하므로, 실행 전에 설치합니다. UE5(1.0 / 0.10.0)는
   wheel 파일로 설치합니다(PyPI의 `carla`는 0.9.x만 있음).

   ```bash
   # CARLA 1.0 (권장): 서버 패키지의 <CARLA_ROOT>/PythonAPI/carla/dist/ 에서 wheel을 가져옴
   scp <user>@<host>:<경로>/carla-1.0-cp310-cp310-linux_x86_64.whl .
   src/kiapi_carla_bridge/scripts/install_carla_client.sh 1.0 ./carla-1.0-cp310-cp310-linux_x86_64.whl

   # CARLA 0.10.0
   src/kiapi_carla_bridge/scripts/install_carla_client.sh 0.10.0 ./carla-0.10.0-cp310-cp310-linux_x86_64.whl

   # CARLA 0.9.16: PyPI에서 설치하므로 wheel이 필요 없음
   src/kiapi_carla_bridge/scripts/install_carla_client.sh 0.9.16
   ```

   클라이언트가 설치돼 있지 않으면 브리지는 시작하지 못합니다. 클라이언트는 `~/.local`에 설치되고,
   한 번 설치하면 wheel 파일을 지워도 실행됩니다. 1.0 / 0.10.0은 PyPI에 없으므로 wheel을 보관해
   두세요. 자세한 내용은 [Python 클라이언트 교체](#python-클라이언트-교체)를 보세요.

6. 연결을 확인하고 실행합니다. config의 `host`가 서버 주소와 다르면 `host:=` 인자로 덮어씁니다.

   ```bash
   ros2 run kiapi_carla_bridge carla_net_check_010
   ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml
   ```

### 다시 빌드

```bash
cd ~/3rdparty/carla/carla_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select kiapi_carla_bridge
source install/setup.bash
```

`ament_cmake` 패키지입니다. 예전 `ament_python`(`setup.py`) 빌드가 남아 있는 워크스페이스에서는
먼저 `rm -rf build/kiapi_carla_bridge install/kiapi_carla_bridge`로 지우고 빌드하세요.

### Docker

ROS 2 Humble(`ros:humble-ros-base-jammy`), carla 클라이언트, `carla_msgs`/`carla_common`(carla_ws의
ros-bridge와 같은 커밋), `display_info_msgs`, `autoware_perception_msgs`/`autoware_planning_msgs`(apt), 이 패키지를
담은 이미지 `kiapi/carla_bridge:1.2.0`(약 1.5 GB)을
만듭니다. 1.0 / 0.10.0 클라이언트는 PyPI에 없으므로 wheel을 `docker/`에 먼저 복사합니다. `display_info_msgs`는
git 저장소가 아니어서 옆 폴더 `carla_ws/src/display_info_msgs`를 추가 빌드 컨텍스트로 넣습니다(compose가
자동으로 지정, `docker build`는 `--build-context display_info_msgs=../display_info_msgs`).

```bash
cd ~/3rdparty/carla/carla_ws/src/kiapi_carla_bridge
cp <CARLA_1.0>/PythonAPI/carla/dist/carla-1.0-cp310-cp310-linux_x86_64.whl docker/
# 또는 0.10.0: cp .../carla-0.10.0-cp310-cp310-linux_x86_64.whl docker/
docker compose -f docker/compose.yaml build                 # CARLA_VERSION=0.9.16 이면 0.9.16 클라이언트(PyPI)
docker compose -f compose.yaml run --rm bridge ros2 run kiapi_carla_bridge carla_gui

docker compose -f docker/compose.yaml run --rm bridge       # 기본 launch (version 010, ioniq5/default)
docker compose -f docker/compose.yaml run --rm bridge \
  ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml vehicle:=mkz operation_mode:=attach
docker compose -f docker/compose.yaml run --rm bridge ros2 run kiapi_carla_bridge carla_net_check_010
docker compose -f docker/compose.yaml run --rm bridge bash  # ROS 환경이 source된 셸
# RTSP — docker_* = Docker 이미지, run_* = 로컬 colcon 워크스페이스
scripts/docker_run_compose.sh build                         # 1.2.0 이미지 (GStreamer 포함)
scripts/docker_rtsp_broadcast.sh                               # CARLA PC: MediaMTX만 시작 (브리지는 직접 launch)
scripts/docker_run_compose.sh launch network:=wired_rtsp_broadcast gui:=true
scripts/docker_run_compose.sh run ros2 launch kiapi_carla_bridge \
  kiapi_carla_rtsp_stream.launch.xml host:=192.168.13.45
scripts/docker_rtsp_broadcast.sh down                          # MediaMTX 중지
# 로컬 (source install/setup.bash 후): scripts/run_rtsp_broadcast.sh / run_rtsp_stream.sh
```

- 네트워크와 IPC는 호스트와 공유합니다(`network_mode: host`, `ipc: host`). CARLA 포트와 ROS 2 토픽을
  호스트의 Autoware 등과 그대로 주고받습니다.
- RMW는 `rmw_cyclonedds_cpp`입니다. 호스트에 `CYCLONEDDS_URI`(파일 경로)가 있으면 그 파일을, 없으면
  `docker/cyclonedds.xml`(lo + 선택적 docker0, lo는 `multicast="true"`)을 마운트합니다.
  `ROS_DOMAIN_ID`도 호스트 값을 따릅니다.
- 스폰 포즈 GUI(`gui:=true` 또는 `carla_gui`)는 호스트 X 서버에 띄우므로 먼저
  `xhost +local:docker`를 실행하세요. 한글은 NanumGothic으로 표시됩니다.
- 이미지의 클라이언트 버전과 다른 서버에는 연결할 수 없습니다(UE5 이미지로 `version:=916` 불가).
- 소스를 고치면 이미지를 다시 빌드합니다. `config/osm`의 PCD/OSM과 SHP 부속 파일 등 설치되지 않는
  파일은 `.dockerignore`로 빌드 컨텍스트에서 뺍니다.

## 사용법

### GUI로 실행 (0.10.0 / 1.0)

```bash
ros2 run kiapi_carla_bridge carla_gui
# 또는 ROS 환경과 빌드 없이 소스 트리에서 바로
~/3rdparty/carla/carla_ws/src/kiapi_carla_bridge/scripts/carla_gui.sh
```

[스폰 포즈 GUI](#스폰-포즈-gui) 하나로 브리지를 켜고 ego 차량 위치를 고릅니다. 시작하면 상단의
host/port(기본 `192.168.13.7:2000`)로 연결하고, 상단 왼쪽이 초록색 `● 연결됨`이 되면 준비된 것입니다.

1. 오른쪽 `실행` 탭에서 `브리지` 카드의 vehicle, param을 고르고 스위치를 켭니다. 카드가 `실행 중`(초록)이
   되면 아래 `명령 로그`에 브리지 출력이 나옵니다. 필요하면 `트래킹 카메라` 카드도 켭니다.
2. `스폰 포즈` 탭의 지도에서 위치를 고릅니다. `스폰 포인트 선택`은 초록 점을 클릭하고, `수동 포즈`는 누른
   곳이 위치, 드래그한 방향이 heading입니다(`차로 스냅`으로 차로 중앙에 맞춤). 오른쪽 드래그는 이동, 휠은 확대입니다.
3. `EGO 차량`의 `순간이동`으로 ego 차량(파란색)을 그 위치로 옮깁니다(속도 0).
4. 브리지 스위치를 끄거나 창을 닫으면 브리지가 차량을 제거하고 서버를 비동기 모드로 되돌립니다. 창을 닫거나
   Ctrl+C를 누르면 GUI가 실행한 명령만 종료합니다.

- 처음부터 고른 위치에서 시작: 스폰 포인트를 클릭한 뒤 `브리지` 카드의 `스폰 포인트 N에서 시작`을 켜고 브리지를 켭니다.
- 시작 위치 저장: 포즈 칸 아래 `spawn_point` / `spawn_point_index` 줄을 `복사`해 config에 붙여 넣습니다.
- `네트워크 점검`, `차량 정보` 카드는 1회 실행이며 결과가 `명령 로그`에 남습니다. 브리지가 연결 직후
  `std::exception`으로 죽으면 서버가 응답하지 않는 경우가 많으니 `네트워크 점검`으로 먼저 확인하세요.
- `--offline`: 서버 없이 지도만 봅니다. `ros2 launch ... gui:=true`로 브리지와 함께 띄울 수도 있습니다.

### 명령줄로 실행

```bash
# 브리지: ego 스폰, 동기 모드로 tick (기본: CARLA 0.10.0, 010/ioniq5/default, 센서 없음)
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml

# Lincoln MKZ (010/mkz/default)
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml vehicle:=mkz

# Wi-Fi / 유선 센서 키트 (ioniq5/wired: 실차 키트 + Alpamayo2-Edge 6카메라)
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml network:=wifi
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml network:=wired
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml network:=wired vehicle:=mkz

# RTSP 송출 (ioniq5/wired_rtsp_broadcast, CARLA PC에서만) + 원격 PC 수신
scripts/docker_rtsp_broadcast.sh                                                               # Docker: MediaMTX만
scripts/docker_run_compose.sh launch network:=wired_rtsp_broadcast gui:=true                          # Docker: 브리지 (+ GUI)
scripts/docker_run_compose.sh run ros2 launch kiapi_carla_bridge \
  kiapi_carla_rtsp_stream.launch.xml host:=192.168.13.45                                # Docker: 원격 수신
scripts/run_rtsp_broadcast.sh                                                                  # 로컬 colcon (source install/setup.bash)
scripts/run_rtsp_stream.sh host:=192.168.13.45                                          # 로컬 colcon

# CARLA 0.9.16 서버 (916/wifi_model3, 916/wired_model3)
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml version:=916 vehicle:=model3
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml version:=916 vehicle:=model3 network:=wired

# NPC 트래픽 포함
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml num_vehicles:=30 num_walkers:=20

# 키보드 teleop (별도 터미널 창을 엶. 또는 현재 터미널에서 실행)
ros2 launch kiapi_carla_bridge kiapi_carla_teleop.launch.xml
ros2 run kiapi_carla_bridge carla_simple_teleop

# 서버 화면(spectator)이 ego 차량을 따라가게 함
ros2 launch kiapi_carla_bridge kiapi_carla_tracking_camera.launch.xml
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml tracking_camera:=true

# teleoperation 서버 화면(/server/display_out)의 차량과 장애물을 CARLA에 표시 (0.10.0)
ros2 launch kiapi_carla_bridge kiapi_carla_teleop_display.launch.xml camera_mode:=vehicle camera_target_id:=1

# 실차 Autoware의 ego, tracking 장애물, local trajectory를 CARLA에 디지털 트윈으로 표시 (0.10.0)
ros2 launch kiapi_carla_bridge kiapi_carla_autoware_display.launch.xml host:=192.168.13.40 camera_mode:=ego

# 게스트: 다른 브리지가 tick하고 있는 서버에 차량(guest_vehicle)을 하나 더 추가 (010/mkz/wifi_guest)
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml operation_mode:=guest vehicle:=mkz network:=wifi host:=192.168.13.7

# 외부 pose로 ego를 옮기고 센서만 발행 (Autoware 실차 pose로 센서 시뮬레이션, 0.10.0)
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml transform_mode:=subscribe subscribe_source:=autoware
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml transform_mode:=subscribe subscribe_source:=teleop vehicle_id:=2
```

Ctrl+C로 종료합니다. 종료 시 노드는 자신이 스폰한 모든 액터를 제거하고 서버를 비동기 모드로
되돌립니다.

### Launch 인자 (`kiapi_carla_bridge.launch.xml`)

| 인자 | 기본값 | 설명 |
|---|---|---|
| `version` | `010` | `010`(CARLA UE5 1.0/0.10.0, `*_010` 실행 파일) 또는 `916`(CARLA 0.9.16). 설치된 Python 클라이언트와 같아야 함 |
| `network` | `default` (010) / `wifi` (916) | param stem: `default`(센서 없음), `wifi`, `wired`, `wired_rtsp_broadcast`([RTSP 송출](#rtsp-송출과-원격-수신-0100--10), CARLA PC에서만), … |
| `vehicle` | `ioniq5` (010) / `model3` (916) | `config/010/<vehicle>/` 폴더 (`ioniq5`, `mkz`, `mustang`, …) 또는 916 이름 |
| `operation_mode` | config (`own`) | `mode.operation`: `own`, `attach`, `passive_attach`, `guest`. [동작 모드](#동작-모드). `guest`이면 `<vehicle>/<network>_guest.yaml`을 읽고 `mode.operation guest`와 NPC 0을 강제하며 트래킹 카메라를 띄우지 않음([게스트 모드](docs/guest_mode.md)) |
| `transform_mode` | config (`publish`) | `mode.transform`: `publish`, `subscribe`(010), `none`. [Transform 모드](#transform-모드) |
| `publish_mode` | config (`direct`) | `mode.publish.select`: ego pose TF 방식, [로컬라이제이션 모드](docs/localization_modes.md) |
| `subscribe_source` | config (`autoware`) | `mode.subscribe.select`: `autoware`, `teleop` |
| `vehicle_id` | config (`1`) | `mode.subscribe.teleop.vehicle_id`: 따라갈 teleop 차량 |
| `attach_sensors` | config (`spawn`) | `mode.attach.sensors`: 센서를 직접 `spawn`하거나 차량에 이미 있는 센서(`existing`) 사용 |
| `params_file` | | 파라미터 파일 전체 경로 (`version`/`network`/`vehicle`/`operation_mode`로 정한 [config](docs/config.md)보다 우선). 게스트 config를 직접 주면 `operation_mode:=guest`도 함께 줌(launch는 config 안의 값을 미리 읽지 못함) |
| `namespace` | 없음 (게스트: `guest`) | 브리지와 트래킹 카메라 노드의 ROS namespace(`/<namespace>/carla_simple_bridge`). 같은 ROS 도메인의 브리지끼리 달라야 함. 토픽은 절대 이름이라 옮겨지지 않음 |
| `host` | config | CARLA 서버 IP |
| `port` | config | RPC 포트 (스트리밍은 `port + 1` 사용) |
| `town` | config | 로드할 맵. `operation_mode own`에서만 적용 |
| `role_name` | config | ego 차량의 role_name. 토픽 접두어와 TF 프레임 이름으로도 사용 |
| `spawn_point_index` | config | 맵 spawn point 번호. 점유되어 있으면 다음 빈 지점 사용 |
| `num_vehicles`, `num_walkers` | config | NPC 트래픽 수 |
| `enable_control` | config | `vehicle_control_cmd`를 CARLA에 적용 (`transform_mode subscribe`에서는 무시) |
| `tracking_camera` | `true` (게스트: `false`) | [트래킹 카메라](#트래킹-카메라) 노드도 함께 실행 |
| `tracking_view` | config (`chase`) | 트래킹 카메라 시점: `top`, `chase` 또는 `free`(010) |
| `gui` | `false` | [스폰 포즈 GUI](#스폰-포즈-gui)도 함께 실행 (`010`만). 같은 config의 `host`, `port`, `role_name`, `vehicle_filter`를 씀 |

기본값이 config인 인자는 지정하지 않으면 config 파일의 값을 쓰고, 지정하면 그 값으로 덮어씁니다.
예를 들어 `version:=916 vehicle:=model3`만 주면 `916/wifi_model3.yaml`의 `num_vehicles: 20`이 적용됩니다.
지정하지 않은 인자는 노드에 `unset.<이름>` 파라미터(빈 문자열)로 남는데, 동작에는 영향이 없습니다.

### config 파일

010 config는 `config/010/<vehicle>/<network>.yaml`이고, `operation_mode:=guest`이면
`<network>_guest.yaml`입니다(예: `mkz/wifi_guest.yaml`). 916은 예전처럼
`<network>_<vehicle>.yaml`입니다. 동작 모드와 ego pose 방식은 config의 `mode` 묶음에 있습니다. 모든
선택지의 설정을 저장해 두고 선택 키로 하나를 고르므로, 모드를 바꿀 때는 선택 키 한 줄이나 launch 인자
하나만 바꿉니다. 010 기본은 `ioniq5/default.yaml`(센서 없음, host `192.168.13.45`). 그 밖의 파라미터와
새 config 만들기는 [config 설정](docs/config.md)을 보세요.

## 토픽

`<role>`은 `role_name`입니다 (기본값 `ego_vehicle`).

| 토픽 | 타입 | 방향 |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | 발행, 시뮬레이션 시간 (`use_sim_time` 설정됨) |
| `/carla/<role>/odometry` | `nav_msgs/Odometry` | 발행, twist는 차량 좌표계 기준 (`transform subscribe`에서는 발행 안 함) |
| `/carla/<role>/vehicle_status` | `carla_msgs/CarlaEgoVehicleStatus` | 발행 |
| `/carla/<role>/vehicle_control_cmd` | `carla_msgs/CarlaEgoVehicleControl` | 구독 (`transform subscribe`에서는 구독 안 함) |
| `/carla/<role>/<sensor>/image`, `.../camera_info` | `sensor_msgs/Image`, `CameraInfo` | 발행 (카메라). `rtsp.enable`이면 RGB 카메라의 `image`는 `publish_image: true`일 때만 |
| `/carla/<role>/<sensor>/image/compressed` | `sensor_msgs/CompressedImage` (JPEG) | 원격 PC의 `carla_rtsp_stream_010`이 발행 ([RTSP 송출](#rtsp-송출과-원격-수신-0100--10)) |
| `/carla/<role>/<sensor>` | `PointCloud2`, `Imu`, `NavSatFix` | 발행 (LiDAR, IMU, GNSS) |

지원 센서 타입: `sensor.camera.rgb`, `sensor.camera.depth`,
`sensor.camera.semantic_segmentation`, `sensor.lidar.ray_cast`, `sensor.other.imu`,
`sensor.other.gnss`. 모든 데이터는 ROS 규약(오른손 좌표계, y축 왼쪽)으로 변환됩니다.

제어 명령은 유효 범위로 제한(clamp)됩니다. 시뮬레이션 시간으로 `cmd_timeout`초 동안 명령이 없으면
차량은 브레이크를 겁니다 (`attach`, `passive_attach`에서는 첫 명령이 도착하기 전까지 아무것도 적용하지 않습니다).

```bash
ros2 topic pub -r 20 /carla/ego_vehicle/vehicle_control_cmd carla_msgs/msg/CarlaEgoVehicleControl \
  "{throttle: 0.5, steer: 0.0, brake: 0.0}"
```

## Transform 모드

`mode.transform`(launch `transform_mode`)은 ego pose의 방향을 정합니다. 센서 프레임은 모든 모드에서 차량
프레임의 static 자식입니다: `<role>/<sensor>`, 카메라 이미지는 `<role>/<camera>/optical`.

```mermaid
flowchart LR
  carla["CARLA ego vehicle"] -->|"publish: odometry + TF"| ros["ROS (Autoware)"]
  ext["Autoware kinematic_state / teleop display_out"] -->|"subscribe: set_transform"| carla
  carla -->|"sensors (every mode)"| ros
```

| `mode.transform` | ego pose | odometry | TF `map -> <role>` | `vehicle_control_cmd` |
|---|---|---|---|---|
| `publish` (기본) | CARLA 물리 | 발행 | 발행 (`mode.publish.select`) | 적용 |
| `subscribe` (010) | 외부 pose로 옮김(물리 끔) | 발행 안 함 | 발행 안 함 | 적용 안 함 |
| `none` | CARLA 물리 | 발행 (`map`) | 발행 안 함 | 적용 |

### publish

ego pose TF 방식은 `mode.publish.select`(launch `publish_mode`)로 고릅니다.

| `mode.publish.select` | ego pose TF | odometry `frame_id` |
|---|---|---|
| `direct` | `map -> <role>` | `map` |
| `evaluate` | `map -> carla_truth` (static identity), `carla_truth -> <role>` | `carla_truth` |
| `gnss` | `map -> <role>`, `map`은 UTM52N (EPSG:32652) 절대좌표 | `map` |
| `osm_based_gnss` | `map -> <role>`, `map`은 `mode.publish.map_projector_info`의 lanelet2/OSM 맵 로컬 좌표 | `map` |
| `truth_utm` | `gnss`와 같은 좌표, 위치는 CARLA 정답(GNSS 센서 불필요) | `map` |
| `osm_based_truth` | `osm_based_gnss`와 같은 좌표, 위치는 CARLA 정답(GNSS 센서 불필요) | `map` |

모드별 위치 출처, 좌표 변환(UTM, `map_projector_info`, OpenDRIVE geoReference), 모드 고르는 법은
[로컬라이제이션 모드](docs/localization_modes.md)를 보세요.

### subscribe (0.10.0)

브리지가 차량을 스폰(또는 attach)하고 물리를 끈 뒤, tick마다 외부에서 받은 pose로 옮깁니다(`set_transform`,
own은 tick 전, passive는 `wait_for_tick` 뒤). 센서는 그대로 발행되므로 실차 pose로 CARLA 센서 데이터를
만들 수 있습니다. ego odometry와 TF는 외부 스택(Autoware 등)의 몫이라 발행하지 않고, 제어 명령도 받지
않습니다. 소스는 `mode.subscribe.select`(launch `subscribe_source`)로 고르고, 소스별 설정은 config에
함께 저장되어 있습니다.

| 소스 | 입력 | 변환 | 설정 (`mode.subscribe.<소스>.*`) |
|---|---|---|---|
| `autoware` | `/localization/kinematic_state` (`nav_msgs/Odometry`, `base_link`, `frame_id` `map`) | [Autoware 표시](#autoware-표시)와 같은 `geo.MapToCarla` | `topic`, `map_frame`(`osm`, `utm`, `carla`), `map_projector_info`, `grid_convergence`, `offset_x`(ioniq5 1.484) |
| `teleop` | `/server/display_out` (`display_info_msgs`)의 `vehicle_id` 차량 | [teleop 표시](#teleop-표시)와 같은 UTM52N -> CARLA | `topic`, `vehicle_id`, `offset_x`, `heading_offset_deg`, `utm_origin` |

- 위치는 `offset_x`만큼 앞으로 옮겨 actor 원점에 맞추고, 높이는 노면 + `mode.subscribe.z_offset`입니다.
- 첫 pose가 오기 전에는 스폰 위치에 둡니다. `mode.subscribe.stale_timeout`(1 s)보다 오래된 pose는 적용하지
  않고 마지막 위치를 유지하며 경고합니다.
- attach한 차량은 종료할 때 물리를 다시 켭니다.
- [teleop 표시](#teleop-표시), [Autoware 표시](#autoware-표시) 노드는 차량을 보여 주기만 하고 센서가 없습니다.
  subscribe는 ego 하나를 센서와 함께 움직입니다.
- GUI에서 `mode`를 subscribe로 켜면 `num_vehicles:=0`·`num_walkers:=0`을 강제합니다(디지털 트윈용 NPC 없음).

```bash
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml transform_mode:=subscribe            # config의 소스 (autoware)
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml transform_mode:=subscribe subscribe_source:=teleop vehicle_id:=2
```

### none

ego pose TF를 발행하지 않습니다. odometry(`map`, CARLA 정답)는 발행하고 차량은 CARLA 물리로 움직입니다.

## 동작 모드

`mode.operation`(launch `operation_mode`)은 tick과 차량을 누가 맡는지 정합니다.

| `mode.operation` | tick | 차량 | 주 용도 |
|---|---|---|---|
| `own` (기본) | 브리지 | 브리지가 스폰 | 브리지 혼자 시뮬레이션 진행 |
| `attach` | 브리지 | 다른 스크립트가 스폰한 `role_name` 차량 | GUI 등으로 미리 스폰한 차량 이어받기 |
| `passive_attach` | 다른 클라이언트 | 다른 클라이언트 | `manual_control.py`, scenario runner가 tick과 차량을 맡고 브리지는 발행만 함. 필요하면 `enable_control:=false` |
| `guest` | 다른 브리지 | 브리지가 스폰 | 다른 브리지가 tick하는 서버에 자기 차량과 센서를 추가. `operation_mode:=guest`, [게스트 모드](docs/guest_mode.md) |

`attach`, `passive_attach`에서는 최대 `mode.attach.timeout`초 동안 차량을 기다리고, 차량이 사라지면 다시
찾습니다. 센서는 `mode.attach.sensors`(`spawn`: config의 센서를 붙임, `existing`: 차량에 이미 붙은 센서 사용)를
따릅니다. `own`, `guest`에서는 다른 클라이언트가 차량을 제거하면 브리지가 종료됩니다.

동작 모드와 transform 모드는 독립적으로 조합됩니다. 예를 들어 `operation_mode:=guest transform_mode:=subscribe`는
다른 브리지가 tick하는 서버에 외부 pose로 움직이는 두 번째 차량을 센서와 함께 추가합니다.

## 키보드 teleop

`carla_simple_teleop`은 `CarlaEgoVehicleControl`을 20 Hz로 발행하며 실제 터미널(tty)이 필요합니다.

| 키 | 동작 |
|---|---|
| `W` / `S` | 가속 / 브레이크 |
| `A` / `D` | 좌 / 우 조향 |
| `Space` | 핸드 브레이크 |
| `Q` | 후진 전환 |

`gnome-terminal`이 없으면 launch 파일에 `terminal:='xterm -e'`를 지정하세요.

## 트래킹 카메라

`carla_simple_tracking_camera`는 CARLA spectator(서버 창의 시점)를 매 시뮬레이션 프레임마다 ego 차량
위치로 옮깁니다. ROS 메시지는 발행하지 않습니다. 서버 tick을 따라가기만 하므로(`wait_for_tick`)
동기 모드의 브리지와 함께 써도 tick에 영향을 주지 않습니다. 차량이 사라지면 `role_name`으로 다시
찾습니다.

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `host`, `port`, `role_name` | config | 서버와 따라갈 차량. launch에서 `version`/`network`/`vehicle`(기본 `wired`)이나 `params_file`로 고른 config의 값을 사용 |
| `view` | `chase` | `top`: 위에서 내려다봄, `chase`: 차량 뒤에서 진행 방향을 봄, `free`(010): spectator를 움직이지 않음 |
| `top_height` | `50.0` | top: 차량 위 높이 [m], 0보다 커야 함 |
| `top_follow_yaw` | `false` | top: 화면을 차량 진행 방향에 맞춰 회전 |
| `chase_distance`, `chase_height` | `8.0`, `3.0` | chase: 차량 뒤 거리, 높이 [m] |
| `chase_pitch` | `-15.0` | chase: 카메라 pitch [deg], ±89 이내 |
| `view_yaw_offset` | `0.0` | (010) chase: 차량 주위를 도는 각도, top: 화면 회전 [deg] |

기본값은 010 차량별 config(`config/010/<vehicle>/<network>.yaml`)의 `view`, `chase_*`, `top_*`,
`view_yaw_offset`에 있고, 같은 파일의 `camera_view`와 시점 값은 [teleop 표시](#teleop-표시) 노드가 씁니다.
모든 파라미터는 launch 인자로 덮어쓸 수 있고, 실행 중에도 바꿀 수 있습니다. 범위를 벗어난 값은 거부됩니다.

```bash
ros2 launch kiapi_carla_bridge kiapi_carla_tracking_camera.launch.xml view:=chase chase_distance:=10.0
ros2 param set /carla_simple_tracking_camera view top
ros2 param set /carla_simple_tracking_camera top_height 30.0
ros2 param set /carla_simple_tracking_camera view_yaw_offset 90.0   # 차량 오른쪽에서 봄
ros2 param set /carla_simple_tracking_camera view free              # 노드가 화면을 놓음
```

서버가 spectator pitch를 -89°로 제한하므로 top 시점은 수직에서 약 1° 기울어져 있습니다.
[스폰 포즈 GUI](#스폰-포즈-gui)의 `트래킹 카메라` 카드에서 화살표 버튼으로 시점을 조정하거나 자유 카메라로
움직일 수 있습니다.

## teleop 표시

`carla_teleop_display_010`(`/teleoperation/teleop_display`)은 teleoperation 서버가 보내는
`/server/display_out`(`display_info_msgs/DisplayInfoTransmit`)을 CARLA 0.10.0 서버에 표시합니다.
`world.tick()`을 호출하지 않으므로 브리지와 함께 돌릴 수 있습니다.

- **차량**: `vehicle_id`마다 actor 하나(`role_name` `teleop_vehicle_<id>`, 물리 끔)를 스폰하고 메시지마다
  옮깁니다. 위치는 UTM52N에서 맵 OpenDRIVE 헤더(또는 `utm_origin`)로 변환하고, 높이는 노면에 맞춥니다.
  메시지가 `stale_timeout`(2 s) 동안 오지 않으면 제거합니다.
- **장애물**: 차량이 검출한 물체는 위험도 색(0 초록, 1 노랑, 그 밖 빨강), 인프라가 검출한 물체는 회색
  debug 상자로 그립니다. `display.object_actors`가 켜져 있으면 `object_models`의 blueprint로 물리 끈
  actor도 스폰하고, 스폰 시 recommended color 중 하나를 랜덤으로 고릅니다. `type`은
  `0=unknown, 1=car, 2=truck, 3=bus, 4=pedestrian, 5=bicycle`(6–255는 unknown). `car`는 blueprint
  **목록**에서 검출 size(L×W×H)와 가장 가까운 모델을 고릅니다.
- **카메라**(`camera_mode`): `vehicle`은 `camera_target_id` 차량을 트래킹 카메라와 같은 chase/top 시점으로
  따라가고, `infra`는 인프라 위에서 내려다보며, `none`과 `manual`은 spectator를 움직이지 않습니다
  (`manual`: GUI 버튼으로 이동). 트래킹 카메라와 동시에 spectator를 움직이지 않도록 하나만 쓰세요.

```bash
ros2 launch kiapi_carla_bridge kiapi_carla_teleop_display.launch.xml                 # 표시만
ros2 launch kiapi_carla_bridge kiapi_carla_teleop_display.launch.xml vehicle:=mkz \
  camera_mode:=vehicle camera_target_id:=1 camera_view:=top
ros2 param set /teleoperation/teleop_display camera_mode infra
ros2 param set /teleoperation/teleop_display camera_target_id 2
```

| launch 인자 | 기본값 | 설명 |
|---|---|---|
| `network`, `vehicle`, `params_file` | `wifi`, `ioniq5` | `host`, `port`와 시점 기본값을 읽을 010 config |
| `host`, `port` | config | CARLA 서버 |
| `input_topic` | `/server/display_out` | 입력 토픽 |
| `display_config_file` | `teleoperation/teleop_display.yaml` | 표시 설정 파일 (상대 경로는 `share/kiapi_carla_bridge/config` 기준) |
| `exclude_vehicle_ids` | 없음 | 표시하지 않을 `vehicle_id` (`'3,5'`) |
| `utm_origin` | OpenDRIVE 헤더 | CARLA 원점의 UTM52N `'easting,northing'` |
| `camera_mode`, `camera_target_id` | `none`, `0` | 카메라 모드와 대상 ID |
| `camera_view`, `chase_*`, `top_*`, `view_yaw_offset` | config | `camera_mode vehicle`의 시점 ([트래킹 카메라](#트래킹-카메라)와 같은 의미) |
| `max_object_actors` | `80` | 동시에 유지할 장애물 actor 수 상한 |

표시 설정 파일(`config/teleoperation/teleop_display.yaml`)은 ROS 파라미터가 아닌 일반 YAML이고, 노드가
0.5초마다 바뀌었는지 확인해 다시 읽습니다. 잘못된 파일은 경고를 남기고 이전 설정을 유지합니다.
GUI teleop 카드의 display 토글·object_models 목록도 이 파일을 읽고 저장합니다.

- `display`: 그릴 항목을 `true`/`false`로 켜고 끕니다. 차량(`vehicles`, `vehicle_label`,
  `vehicle_heading`, `vehicle_path`, `risk_range`), 장애물(`vehicle_objects`, `infra_objects`,
  `object_actors`, `object_box`, `object_arrow`, `object_label`), 인프라(`infra_label`, `infra_range`).
- `vehicle_models`: `vehicle_id`별 blueprint, `offset_x`(서버 위치 -> actor 원점, 앞쪽 [m]), `color`.
  등록하지 않은 ID는 `default`를 씁니다. 모델을 바꾸면 그 차량을 다시 스폰합니다.
- `object_models`: 검출 type별 blueprint. `null`이면 상자만. `car`는 목록(크기 매칭), 나머지는 문자열
  하나. 서버에 없는 id는 경고 후 제외/`null`.
- `infra_cameras`: `infra_id`별 `camera_mode infra` 시점(`height`, `min_height`, `yaw`, `pitch`, `offset`).

heading이 RViz2와 다르게 보이면 `display.vehicle_heading: true`로 받은 heading 화살표를 함께 그려 보고,
필요하면 파라미터 `heading_offset_deg`로 보정합니다.

## Autoware 표시

`carla_autoware_display_010`(`/autoware/autoware_display`)은 Autoware(실차)의 ego pose, tracking 장애물,
local trajectory를 CARLA 0.10.0 서버에 디지털 트윈으로 표시합니다. 브리지와 반대 방향(Autoware -> CARLA)이고,
`world.tick()`을 호출하지 않으므로 브리지 없이 비동기 서버에 단독으로 띄웁니다(동기 서버면 tick하는
클라이언트가 따로 있어야 화면이 갱신됩니다).

```mermaid
flowchart LR
  aw["Autoware"] -->|"kinematic_state, tracking/objects, trajectory, route_marker"| node["carla_autoware_display_010"]
  node -->|"map -> CARLA (geo.MapToCarla), actor ApplyTransform, debug draw, spectator"| carla["CARLA 0.10.0 server"]
```

| 입력 토픽 (launch 인자) | 타입 | 표시 |
|---|---|---|
| `/localization/kinematic_state` (`pose_topic`) | `nav_msgs/Odometry` | ego actor(`role_name` `autoware_display_ego`, 물리 끔). `base_link`(뒤 차축)에서 `ego_model.offset_x`만큼 앞으로 옮겨 actor 원점에 맞춤 |
| `/perception/object_recognition/tracking/objects` (`objects_topic`) | `autoware_perception_msgs/TrackedObjects` | 분류별 색 debug 상자, 방향 화살표, 라벨, 분류별 blueprint actor(`autoware_display_object`) |
| `/planning/trajectory` (`trajectory_topic`) | `autoware_planning_msgs/Trajectory` | 노면 위 선(Autoware RViz와 같은 속도 색: 0 보라 `63,46,227` -> `trajectory_max_speed`/2 청록 `32,138,174` -> `trajectory_max_speed`(10.8 km/h = RViz `Color Border Vel Max` 3 m/s) 이상 초록 `0,230,120`), 첫 정지점 빨간 막대 |
| diffusion planner `.../diffusion_planner_node/debug/route_marker` (`route_topic`) | `visualization_msgs/MarkerArray` | route 차선 경계(LINE_STRIP `lane_lb`, `lane_rb`; 파라미터 `route_namespaces`)를 노랑-주황 `230,166,0` 선으로. 중심선(`lane`)과 구(`sphere`)는 안 그림 |

토픽 인자를 `none`으로 주면 그 항목은 구독하지 않습니다. 모든 메시지는 `frame_id`가 `map`이어야 합니다.
`/planning/trajectory`는 control이 따라가는 planning 최종 출력(`planning_validator`)입니다. 2025년 이전 Autoware는
`trajectory_topic:=/planning/scenario_planning/trajectory`로 줍니다. 시작 5초 뒤에도 발행자가 없는 입력 토픽은
경고합니다(토픽 이름, `ROS_DOMAIN_ID`, RMW 확인).

- **좌표**(`map_frame`): `osm`(기본, `map_projector_info`의 lanelet2 맵 로컬 좌표, 실차 `kiapi_260107`),
  `utm`(UTM52N 절대좌표), `carla`(CARLA world ROS 규약, 맵 `kiapi_260107_carla`). 브리지 `mode.publish.select`
  `osm_based_*`, `gnss`/`truth_utm`, `direct`의 역변환이라 브리지가 낸 pose를 그대로 넣으면 같은 CARLA pose로
  돌아옵니다(KIAPI에서 위치 0 cm, yaw 0.01° 이내). `grid_convergence`(기본 `true`)는 브리지가 넣는 UTM 자오선
  수렴각(약 0.35°) 회전을 되돌립니다. 높이는 Autoware z 대신 CARLA 노면(`get_waypoint`) + `z_offset`입니다.
- **장애물**: `classification` 중 확률이 가장 큰 분류를 씁니다. `orientation_availability`가 `UNAVAILABLE`이면
  화살표를 그리지 않고, `SIGN_UNKNOWN`이면 양방향 선을 그립니다. `is_stationary` 물체는 흐린 색입니다. actor는
  상자 중심에 bounding box 중심을, 노면에 바닥을 맞추며 `max_object_actors`(50)개까지 만듭니다. 메시지에서
  사라진 물체는 `object_stale_timeout`(0.5 s) 후 제거합니다.
- **trajectory**: `trajectory_resolution`(0.5 m)보다 가까운 점은 건너뛰고 `trajectory_max_length`(150 m)까지,
  `trajectory_rate_hz`(5 Hz)로 그립니다.
- **route 경계**: 최대 `route_rate_hz`(5 Hz)로 그리고, 선은 다음 메시지가 올 때까지(직전 간격의 1.25배, 최대 2 s)
  남깁니다. diffusion planner는 약 3 Hz로 냅니다(`publish_debug_route: true`일 때).
- **정리**: ego pose가 `stale_timeout`(2 s) 동안 없으면 ego actor를 제거하고, 다시 오면 스폰합니다. 종료할 때
  자신이 만든 actor를 모두 제거하고, 시작할 때 이전 실행이 남긴 `autoware_display_*` actor도 제거합니다.
- **카메라**(`camera_mode`): `ego`는 ego를 [트래킹 카메라](#트래킹-카메라)와 같은 chase/top 시점으로 따라가고,
  `none`은 spectator를 움직이지 않습니다. 트래킹 카메라나 teleop 표시 카메라와 동시에 쓰지 마세요.

[GUI](#스폰-포즈-gui)의 `실행` 탭 `Autoware 표시` 카드로도 띄울 수 있습니다.

```bash
source ~/autoware_dep_ws/install/setup.bash       # autoware_perception_msgs (없으면 apt, 아래 참고)
source ~/3rdparty/carla/carla_ws/install/setup.bash
ros2 launch kiapi_carla_bridge kiapi_carla_autoware_display.launch.xml host:=192.168.13.40
ros2 launch kiapi_carla_bridge kiapi_carla_autoware_display.launch.xml host:=192.168.13.40 \
  camera_mode:=ego camera_view:=top
ros2 launch kiapi_carla_bridge kiapi_carla_autoware_display.launch.xml map_frame:=carla   # 맵 kiapi_260107_carla
ros2 launch kiapi_carla_bridge kiapi_carla_autoware_display.launch.xml objects_topic:=none  # 장애물 끔
ros2 param set /autoware/autoware_display camera_mode ego
```

| launch 인자 | 기본값 | 설명 |
|---|---|---|
| `network`, `vehicle`, `params_file` | `wifi`, `ioniq5` | `host`, `port`, `mode.subscribe.autoware.map_projector_info`와 시점 기본값을 읽을 010 config |
| `host`, `port` | config | CARLA 서버 |
| `pose_topic`, `objects_topic`, `trajectory_topic`, `route_topic` | 위 표 | 입력 토픽, `none`이면 끔 |
| `display_config_file` | `autoware/autoware_display.yaml` | 표시 설정 파일 (상대 경로는 `share/kiapi_carla_bridge/config` 기준) |
| `map_frame` | `osm` | Autoware `map` 좌표계: `osm`, `utm`, `carla` |
| `map_projector_info` | config `mode.subscribe.autoware.map_projector_info` (`osm/kiapi_260107/map_projector_info.yaml`) | `map_frame osm`의 Autoware `map_projector_info.yaml`. Autoware와 같은 파일이어야 함 |
| `grid_convergence` | `true` | UTM 자오선 수렴각 보정 (`osm`, `utm`) |
| `utm_origin` | OpenDRIVE 헤더 | CARLA 원점의 UTM52N `'easting,northing'` (맵 헤더에 geoReference가 없을 때) |
| `camera_mode` | `none` | `none`, `ego` |
| `camera_view`, `chase_*`, `top_*`, `view_yaw_offset` | config | `camera_mode ego`의 시점 |

그 밖의 노드 파라미터: `max_rate_hz`(ego, 20), `objects_rate_hz`(10), `trajectory_rate_hz`(5), `route_rate_hz`(5),
`route_namespaces`(`lane_lb, lane_rb`), `debug_life_time`(0.25 s), `stale_timeout`, `object_stale_timeout`,
`max_object_actors`, `trail_life_time`(30 s), `trajectory_resolution`, `trajectory_max_length`,
`trajectory_max_speed`(km/h, 10.8), `trajectory_label_interval`(10 m), `z_offset`.

표시 설정 파일(`config/autoware/autoware_display.yaml`)은 teleop 표시와 같은 방식으로 0.5초마다 다시 읽습니다.

- `display`: ego(`ego`, `ego_label`, `ego_heading`, `ego_trail`), 장애물(`object_actors`, `object_box`,
  `object_arrow`, `object_label`, `stationary_dim`), trajectory(`trajectory`, `trajectory_velocity_color`,
  `trajectory_stop_point`, `trajectory_labels`, `trajectory_bounds`), route 경계(`route_bounds`)를
  `true`/`false`로 켜고 끕니다.
- `ego_model`: `blueprint`(서버에 있어야 함, 기본 `vehicle.kiapi.ioniq5`), `offset_x`(뒤 차축 -> actor 원점, 1.484),
  `width`(`trajectory_bounds` 폭, 1.896), `color`. blueprint나 color를 바꾸면 ego를 다시 스폰합니다.
- `object_models`: 분류(`unknown`, `car`, `truck`, `bus`, `trailer`, `motorcycle`, `bicycle`, `pedestrian`,
  `animal`, `hazard`, `over_drivable`, `under_drivable`)별 blueprint. `null`이면 상자만 그립니다. 0.10.0에는 2륜차가
  없고 보행자는 `walker.pedestrian.0015`~`0052`입니다. 서버에 없는 blueprint는 경고 후 `null`로 씁니다.
- `object_colors`: 분류별 상자/화살표 색 `"r,g,b"`.
- `style`: 그리는 항목별 모양. 빠진 항목과 값은 기본값을 씁니다. CARLA debug draw는 선, 화살표, 상자 테두리,
  점, 글자만 있어 면(polygon)은 채우지 못합니다.

  | 항목 | 값 (기본) |
  |---|---|
  | `text` | `color`(흰색): `ego_label`, `object_label`, `trajectory_labels` |
  | `ego_heading` | `thickness`(0.15), `arrow_size`(0.5), `length`(5.0 m), `color`(cyan) |
  | `ego_trail` | `thickness`(0.1), `color`(초록), `line`(`solid`), `dash`, `gap`(1.0 m) |
  | `object_box`, `object_arrow` | `thickness`(0.1), 화살표 `arrow_size`(0.3). 색은 `object_colors` |
  | `stationary_dim` | `factor`(0.5): 정지 물체 색 배율 (0~1) |
  | `trajectory` | `thickness`(0.15), `color_min`/`color_mid`/`color_max`(속도 색, Autoware RViz 값), `color`(노랑, `trajectory_velocity_color` 끔일 때), `line`, `dash`, `gap` |
  | `trajectory_bounds` | `thickness`(0.05), `color`(흰색), `line`, `dash`, `gap` |
  | `trajectory_stop_point` | `thickness`(0.3), `height`(2.0 m), `color`(빨강) |
  | `route_bounds` | `thickness`(0.15), `color`(`230,166,0`, diffusion planner 경계 색), `line`, `dash`, `gap` |

  `line`은 `solid`, `dashed`(`dash` m 그리고 `gap` m 건너뜀), `dotted`(`gap` m마다 `thickness` 크기의 네모 점)입니다.
  trajectory는 `trajectory_rate_hz`마다 다시 그리고 깜빡이지 않게 앞 프레임이 다음 프레임까지 남아, 차가
  움직이면 파선/점선이 겹쳐 보일 수 있습니다.

`autoware_perception_msgs`는 `/opt/ros/humble`에 기본으로 없습니다. `~/autoware_dep_ws`(1.9.0)를 source하거나
`sudo apt install ros-humble-autoware-perception-msgs`(1.13.0)로 설치합니다. `autoware_planning_msgs`는 apt로
이미 설치돼 있습니다. 메시지 정의가 Autoware(`autoware_latest` 컨테이너)와 달라지면 구독이 안 되므로 같은 버전을
쓰고, `ROS_DOMAIN_ID`와 RMW도 Autoware와 맞춥니다.

## 스폰 포즈 GUI

`carla_gui`는 `maps/`의 HD 맵 SHP(기본은 KIAPI 주행시험장)를 CARLA 좌표로 그리고,
그 위에서 ego 차량 위치를 고르는 독립 GUI(PyQt5, teleoperation DPU 런처/모니터와 같은 다크 테마)입니다.
ROS 노드가 아니며 CARLA 0.10.0 클라이언트만 씁니다. 화면 오른쪽이 CARLA x(동쪽), 위쪽이 북쪽(-CARLA y)
입니다. `python3-pyqt5`, `python3-psutil`, `geopandas`가 필요합니다.

```bash
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml gui:=true   # 브리지와 함께
ros2 run kiapi_carla_bridge carla_gui                  # 시작할 때 서버에 연결
ros2 run kiapi_carla_bridge carla_gui --config config/010/ioniq5/default.yaml  # config의 host 등 사용
ros2 run kiapi_carla_bridge carla_gui --offline        # SHP만 (나중에 상단 "연결")
ros2 run kiapi_carla_bridge carla_gui --role-name ego_vehicle --filter vehicle.lincoln.mkz
ros2 run kiapi_carla_bridge carla_gui --offline --map 헐티로   # 다른 HD 맵으로 시작
scripts/carla_gui.sh --offline                         # ROS 없이 소스 트리에서 (옵션은 같음)
```

GUI 자체는 ROS를 쓰지 않습니다. `scripts/carla_gui.sh`는 ROS를 source하지 않고, 빌드하지 않은 소스의
`kiapi_carla_bridge` 패키지와 `maps/`를 그대로 씁니다. 실행 전에 필요한 Python 모듈(PyQt5, numpy, psutil,
PyYAML, geopandas, carla 0.10.0 클라이언트)을 확인하고, 없으면 설치 방법을 출력합니다. `실행` 탭의 브리지
등은 ROS 명령이므로 그때만 GUI가 `/opt/ros/humble/setup.bash`와 워크스페이스의 `install/setup.bash`를
source합니다(빌드된 워크스페이스 필요).

`gui:=true`로 띄우면 GUI는 브리지와 같은 config 파일에서 `host`, `port`, `timeout`,
`role_name`, `vehicle_filter`를 읽고, launch의 `host:=`, `port:=`, `role_name:=`도 그대로 따릅니다.
GUI 창을 닫아도 브리지는 계속 돌아갑니다. 명령줄 옵션(`--host` 등)은 `--config`보다 우선합니다.

- **지도 조작**: 왼쪽 클릭은 아래 "지도 클릭" 동작, 오른쪽(또는 가운데) 드래그는 이동, 휠은 커서 위치
  중심 확대입니다. 상단 `전체 보기`, `EGO로 이동`과 `EGO 따라가기` 토글로 시점을 바꿉니다.
- **HD 맵**: `지도 레이어`의 `HD 맵` 콤보박스에서 `maps/` 아래 SHP 폴더(국토지리정보원 정밀도로지도
  `(B110)정밀도로지도_*`의 각 구간, 39개)를 고릅니다. 이름은 `<데이터셋> / <구간>`이고, 기본값은
  `대구_규제프리존 / SEC06_대구주행시험장 / KIAPI_SHP_260107 (final)`(`--map`, 이름의 일부)입니다.
  `--maps-dir`로 다른 루트를, `--shp-dir`로 목록 밖의 폴더 하나를 더할 수 있습니다. 파일 이름에 접두어가
  붙은 구간(`…_SEC07_2025_a2_link.shp`)과 신규 스키마(NT2_LINK, RM1_LANELINE, SF* 등, A2/B2/C* 등으로
  표시)도 읽고, UTM52N이 아닌 좌표계(EPSG:5179)는 UTM52N으로 바꿉니다. 맵 좌표는 KIAPI(또는 연결한 서버
  맵) 원점 기준이므로, CARLA 서버에 없는 대구 시내/고속국도 맵은 보기용입니다.
- **화면 안 모든 HD 맵** (기본 켬): 고른 맵 외에 화면에 걸친 맵도 백그라운드에서 화면 중심에 가까운
  것부터 하나씩 불러와 함께 그립니다. 아직 불러오지 않은 맵은 점선 상자와 이름으로 표시되고, 진행 상황은
  토글 옆에 나옵니다. 0.3 px/m보다 축소하면 A2, B2, C3만 2 m로 단순화해 그리므로(점 약 1/20), 39개를
  모두 띄워도(약 26초, 메모리 약 650 MB) 다시 그리기가 0.1초 정도입니다. 화면 밖 맵은 12개까지 캐시에
  남고, 토글을 끄면 모두 해제합니다. 차로 스냅은 화면에 그려진 맵의 A2_LINK 중 가장 가까운 것에 맞춥니다.
- **지도 레이어**: A2(차로 중심선), B2(차선, 중앙선은 노랑, 점선은 점선), C3(방호시설), B3(노면표시),
  C4(과속방지턱), C1(신호등) 등을 토글로 켜고 끕니다. 고른 HD 맵에 없는 레이어는 비활성(점선)입니다.
  색은 connect_node SHP 지도(`shp_visualize.py`)와 같습니다.
- **스폰 포인트**: 서버에 연결되면 맵 스폰 포인트를 초록 화살표로 겹쳐 그리고, 확대하면 번호가
  보입니다. 마우스를 올리면 번호와 좌표가 노랗게 표시됩니다. KIAPI 맵의 스폰 포인트 중 일부(원선회로 등)는
  SHP에 차로가 없는 곳에 있습니다.
- **포즈 지정** (주황색 차량):
  - `스폰 포인트 선택`: 커서 아래 스폰 포인트를 고릅니다.
  - `수동 포즈`: 누른 곳이 위치이고, 드래그한 방향이 heading입니다. `차로 스냅`을 켜면 5 m 이내의
    A2_LINK 차로 중심선에 위치와 방향을 맞춥니다.
  - 포즈 칸(x, y, z, yaw)을 직접 고치고 `입력값 적용`(또는 Enter)을 눌러도 됩니다.
- **z**: 수동 포즈의 z는 SHP 고도에서 구하고, 서버에 연결되어 있으면 `world.ground_projection`으로
  노면 높이를 다시 구합니다. 여기에 `--z-clearance`(기본 0.5 m)를 더합니다.
- **결과**: 패널에 config에 붙여 넣을 수 있는 `spawn_point: "x, y, z, roll, pitch, yaw"`와(스폰 포인트를
  골랐으면) `spawn_point_index`가 표시되고, `복사`로 클립보드에 넣습니다.
- **순간이동**: `role_name`이 같은 차량(파란색)을 그 포즈로 옮기고(`set_transform`) 속도를 0으로 만듭니다.
  실행 중인 브리지와 함께 쓸 수 있습니다. 동기 모드에서는 브리지의 다음 tick에 적용됩니다.
- **스폰**: 그 `role_name`의 차량이 없을 때 `blueprint`로 스폰합니다. 콤보박스에는 연결 시 서버의 차량 blueprint 목록이 채워지고, 초기값은
  `--filter`이며 `vehicle.kiapi.*` 같은 패턴도 직접 입력할 수 있습니다. 차량은 GUI를 닫아도
  서버에 남으므로, 브리지를 `operation_mode:=attach`로 실행해 이어받습니다.
- **차량 라이트**: ego에 `set_light_state`로 전조등·브레이크·방향지시등 등을 시험합니다. 블루프린트에
  Light 컴포넌트가 있어야 화면에 보입니다.

```bash
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml vehicle:=ioniq5 operation_mode:=attach
```

오른쪽 패널의 **`실행` 탭**에서는 teleoperation DPU 런처처럼 명령을 카드의 스위치로 켜고 끕니다. 카드
테두리와 왼쪽 막대 색이 상태(꺼짐, 시작 중, 실행 중, 종료 중, 실패)를 나타내고, 카드를 클릭하면 아래
`명령 로그`에 그 명령의 출력이 나옵니다. 모든 명령은 상단의 `host`/`port`와 `스폰 포즈` 탭의
`role_name`을 쓰며, 실행될 명령줄이 카드 아래에 표시됩니다.

| 카드 | 명령 | 옵션 |
|---|---|---|
| 브리지 | `kiapi_carla_bridge.launch.xml` (`tracking_camera:=false gui:=false`) | **1) mode** `publish`/`subscribe`/`none` → **2) publish:** vehicle+param+TF → **3) subscribe:** source(`autoware`/`teleop`)+ID. operation·스폰 포인트. subscribe면 NPC 0 강제. **param `wired_rtsp_broadcast`:** CARLA PC broadcast — `host:=127.0.0.1` 강제, MediaMTX(:8554) 없으면 `docker_run_compose.sh mediamtx` 기동, mux로 `vehicle_control_cmd` 구독. **표시만이면 아래 표시 카드** |
| RTSP stream | `kiapi_carla_rtsp_stream.launch.xml` (`carla_rtsp_stream_010`) | **원격 PC:** vehicle+param(기본 `wireless_rtsp_stream`). 연결 패널 `host`=CARLA PC. 센서 구독·재발행, 로컬 cmd → mux 중계 |
| 트래킹 카메라 | `kiapi_carla_tracking_camera.launch.xml` (브리지 카드의 params_file) | view, 시점 조정, 자유 카메라 |
| 게스트 브리지 | `kiapi_carla_bridge.launch.xml operation_mode:=guest vehicle:=mkz network:=wifi` | |
| teleop 표시 | `kiapi_carla_teleop_display.launch.xml` (브리지 카드의 params_file) | **표시만(센서 없음, 브리지 subscribe 불필요)**. display 토글·object_models, camera, **차량 추적**/**인프라 초점**, 시점·수동 카메라 |
| Autoware 표시 | `kiapi_carla_autoware_display.launch.xml` (브리지 카드의 params_file) | **표시만(센서 없음, 브리지 subscribe 불필요)**. 표시 설정, `map_frame`, camera(`none`/`ego`)/view, 시점·자유 카메라 |
| 네트워크 점검 | `carla_net_check_010` (1회) | 스트림 테스트(`--stream`, 브리지를 끄고 실행) |
| 차량 정보 | `carla_vehicle_info_010 --filter <blueprint>` (1회) | 정적 값만(`--no-drive`, 기본 켬) |

- **시점 조정** (트래킹 카메라, teleop 표시의 `camera vehicle`, Autoware 표시의 `camera ego`): ⟲ ⟳ 차량 주위 회전, ↑ ↓ 높이, ＋ − 거리,
  ⤴ ⤵ pitch(chase만), ⌂ config 값으로 초기화. 시작 값은 브리지 카드의 vehicle·param에 맞는
  `config/010/<vehicle>/<param>.yaml`에서 읽습니다. 노드가 실행 중이면 0.3초 뒤 `ros2 param load`로
  바로 반영하고, 꺼져 있으면 다음 실행의 launch 인자로 넘깁니다. 현재 값은 버튼 옆에 표시됩니다.
- **자유 카메라** ↑ ↓ ← → 앞뒤좌우, ⇑ ⇓ 위아래, ↺ ↻ 좌우 회전, ⤴ ⤵ 위아래 보기: GUI가 spectator를 직접
  옮기며, 이동/회전 간격은 옆 칸에서 정합니다. 트래킹 카메라 카드에서 누르면 view가 `free`로, teleop 카드에서
  누르면 camera가 `manual`로, Autoware 카드에서 누르면 camera가 `none`으로 바뀌어 노드가 화면을 놓습니다.
  다시 따라가게 하려면 트래킹 카메라는 view를 `chase`/`top`으로, teleop 표시는 camera를 `vehicle`로,
  Autoware 표시는 camera를 `ego`로 고르고 `적용`을 누릅니다.
- spectator를 움직이는 카드(트래킹 카메라, teleop 표시, Autoware 표시)를 시작하거나 카메라를 적용할 때 다른
  카드도 spectator를 움직이는 중이면 명령 로그에 경고를 남깁니다.
- 같은 `role_name` 차량이 이미 있는데 operation `own`으로 브리지를 켜면 `attach`로 이어받을지 묻습니다.
- 끌 때는 프로세스 그룹에 SIGINT를 보내고(브리지가 차량을 제거하고 서버를 비동기 모드로 되돌림), 10초 안에
  끝나지 않으면 SIGTERM, SIGKILL을 보냅니다.
- 터미널 등 GUI 밖에서 실행된 브리지, 트래킹 카메라, 게스트 브리지도 `실행 중 · 외부에서 실행됨`으로
  표시되고, 확인을 거쳐 끌 수 있습니다.
- 창을 닫거나 터미널에서 Ctrl+C를 누르면 GUI가 실행한 명령만 종료합니다(외부 프로세스는 그대로 둠).
- ROS 환경이 source되지 않은 셸에서 GUI를 띄워도, 명령은 `/opt/ros/humble/setup.bash`와 이 워크스페이스의
  `install/setup.bash`를 source한 뒤 실행됩니다.

**`트래픽` 탭**은 서버의 NPC 차량(`role_name` `autopilot`, 브리지가 띄운 것 포함)과 보행자를 Traffic Manager로
제어합니다. GUI는 tick하지 않으므로 브리지 등 tick 클라이언트가 있을 때 바로 보입니다. TM은 트래픽 조작 시에만
연결해 브리지가 TM-Server가 되도록 하고, GUI가 먼저 TM을 잡은 뒤에는 월드 sync에 맞춰 TM sync를 켭니다.

- **수량**: `새로고침`(목록·수량 다시 읽기), 목표 수에 `맞추기`(부족하면 스폰·아래 행동 적용, 남으면 제거),
  `전부 제거`(autopilot 차량·보행자 전부).
- **행동**: **목표 속도**(절대 km/h, TM `set_desired_speed`, 기본 40), 차간거리, 자동 차선변경, 신호/차량/보행자
  무시 %. `전역 적용`(모든 NPC 차량) 또는 `선택에 적용`. 선택 차량에는 그 구간 제한·현재 속도(km/h)를 참고로
  표시하고, `강제 좌측`/`강제 우측` 차선변경과 `Autopilot ON`/`OFF`도 가능합니다. `선택 삭제`로 목록 항목을
  제거합니다.
- **수동 스폰**: `스폰 포즈` 탭의 포즈와 blueprint로 차량 또는 보행자를 하나 스폰합니다. 차량은 스폰 직후 위
  행동 값을 적용합니다. Traffic Manager 포트는 config `tm_port` 또는 `--tm-port`(기본 8000)입니다.

**`시간·날씨` 탭**은 서버의 날씨(`world.set_weather`)와 태양 위치를 바꿉니다. 연결할 때와 `서버 값 읽기`를
누를 때 서버의 현재 값을 불러오고, `바꾸면 바로 적용`(기본 켬)이면 값을 바꾼 0.2초 뒤 서버에 보냅니다(끄면
`적용`을 누를 때만). 동기 모드에서 tick하는 클라이언트가 없으면 화면에는 다음 tick에 반영됩니다.

- **프리셋**: `carla.WeatherParameters`의 프리셋(ClearNoon, HardRainNight, DustStorm 등)을 불러옵니다.
  프리셋의 방위각은 -1이라 현재 방위각을 유지합니다.
- **시각 (태양 위치)**: 날짜와 시각(KST)을 고르면 맵 원점(서버 맵의 geoReference, 연결 전에는 KIAPI:
  위도 35.644°, 경도 128.390°)에서의 실제 태양 고도/방위각(NOAA 근사식, 약 0.5°)을 계산합니다. 고도가
  0° 아래면 밤입니다. `시간 흐름`을 켜면 시각을 고른 배속(1×~3600×, 벽시계 기준)으로 진행시키며 계속
  적용합니다. 고도/방위각을 직접 바꾸거나 프리셋을 불러오면 시간 흐름이 꺼집니다.
- **방위 보정**: CARLA `sun_azimuth_angle` = 진북 기준 태양 방위 + 보정(기본 90°). CARLA가 방위각의 기준을
  문서화하지 않아 가정한 값이므로, 오전(태양이 동쪽)에 그림자가 서쪽으로 지지 않으면 이 값을 바꿉니다.
- **날씨**: 구름, 비, 물웅덩이, 노면 젖음, 바람, 안개(농도, 시작 거리, 높이 감쇠), 황사. **산란 (고급)**:
  산란 세기, Mie/Rayleigh 산란. 슬라이더 범위 밖의 서버 값은 직접 바꾸기 전까지 그대로 보냅니다.
- CARLA 0.10 Python API에는 `world.get_lightmanager()`가 없어 가로등은 바꾸지 않습니다.

SHP -> CARLA 변환은 로드된 맵 OpenDRIVE 헤더의 `geoReference`와 `offset`을 씁니다(KIAPI: UTM52N,
x 444800, y 3944600, z 40). 서버에 연결하기 전에는 `--offset`(기본 KIAPI 값)을 씁니다. GUI는
`world.tick()`을 호출하지 않으므로, 동기 모드 서버에서 tick하는 클라이언트가 없으면 ego 위치가 갱신되지
않고 패널에 `world tick 없음`이 표시됩니다.

## 네트워크

동기 모드에서는 매 tick마다 모든 센서 데이터를 기다리므로 네트워크 대역폭이 시뮬레이션 속도를
제한합니다. `carla_net_check`로 연결을 점검하고, `--stream`으로 센서 처리량을 재서 config별 속도를
추정합니다(브리지를 끄고 실행).

```bash
ros2 run kiapi_carla_bridge carla_net_check_010 --stream
ros2 run kiapi_carla_bridge carla_net_check --stream   # CARLA 0.9.16
```

출력 해석, 추정 계산식, config별 필요 대역폭과 센서 줄이는 법은 [네트워크 점검](docs/network_check.md)을
보세요.

## RTSP 송출과 원격 수신 (0.10.0 / 1.0)

CARLA의 센서 스트리밍(2001)은 압축 없는 원본이라 `ioniq5/wired`(720p 카메라 7대 + 128채널 LiDAR)는 약
2630 Mbit/s가 필요합니다. RTSP 모드는 브리지를 CARLA와 같은 PC에서 돌려 2001을 loopback에 두고, 원격
PC로는 압축한 카메라와 나머지 센서만 보냅니다. 호스트 사이에는 DDS를 쓰지 않습니다.

| 모드 | config | 실행 위치 | 동작 |
|---|---|---|---|
| RTSP 끔 | `wired` 등 | 아무 PC | 지금과 같음: CARLA 2001 → 브리지 → DDS |
| **broadcast** | `ioniq5/wired_rtsp_broadcast` | CARLA PC (`host`가 로컬 주소가 아니면 오류로 종료) | RGB 카메라 → H.264 RTSP(8554, 카메라마다 path `carla/<camera>`), LiDAR/IMU/GNSS/CameraInfo/TF/`/clock`/odometry → TCP sensor mux(8555); mux로 `vehicle_control_cmd` 구독 |
| **stream** | `ioniq5/wireless_rtsp_stream` | 원격 PC (`carla_rtsp_stream_010`) | RTSP/mux 구독 → 로컬 DDS 센서(`CompressedImage` 등); 로컬 `vehicle_control_cmd` → mux → 브리지 |

스폰 포즈 GUI 실행 탭: CARLA PC에서는 브리지 카드 param을 `wired_rtsp_broadcast`로 두고 시작(MediaMTX·loopback host 자동). 원격 PC에서는 **RTSP stream** 카드(기본 `wireless_rtsp_stream`, host=CARLA PC)를 켭니다.

`docker_rtsp_broadcast.sh` / `docker_rtsp_stream.sh`는 브리지·수신 노드를 자동으로 띄우지 않습니다.
MediaMTX만 다루거나 실행 명령을 보여 주고, launch는 `docker_run_compose.sh`로 직접 합니다.
GUI를 쓰려면 launch에 `gui:=true`를 넣습니다([스폰 포즈 GUI](#스폰-포즈-gui)). Docker GUI는
`xhost +local:docker`가 필요합니다(`docker_run_compose.sh launch ... gui:=true`가 처리).

```bash
# CARLA PC — Docker
scripts/docker_run_compose.sh build
scripts/docker_rtsp_broadcast.sh                              # MediaMTX만
scripts/docker_run_compose.sh launch network:=wired_rtsp_broadcast gui:=true   # 브리지 + carla_gui
scripts/docker_run_compose.sh launch network:=wired_rtsp_broadcast             # 브리지만

# CARLA PC — 로컬 colcon (source install/setup.bash)
scripts/run_rtsp_broadcast.sh                                 # MediaMTX + 브리지 + GUI (로컬)
scripts/run_rtsp_broadcast.sh --no-gui

# 원격 PC (host는 CARLA PC 주소; GUI 없음)
scripts/docker_run_compose.sh run ros2 launch kiapi_carla_bridge \
  kiapi_carla_rtsp_stream.launch.xml host:=192.168.13.45
scripts/run_rtsp_stream.sh host:=192.168.13.45         # 로컬 colcon
```

- 대역폭: 카메라 7대 × 약 4 Mbit/s(`rtsp.bitrate_kbps`) + LiDAR 약 220 Mbit/s + 작은 토픽. Wi-Fi에서는
  LiDAR가 대부분을 차지합니다([대역폭 가이드](docs/network_check.md#대역폭-가이드)).
- 지연: 인코딩 → MediaMTX → 디코딩 → JPEG가 720p 카메라 7대에서 중앙값 약 15 ms(테스트 영상 기준). 수신
  쪽은 IDR 프레임부터 디코딩하므로 연결 직후 최대 `rtsp.key_int` 프레임(1초)을 기다립니다.
- stamp: 각 H.264 프레임에 CARLA 시뮬레이션 stamp를 SEI로 넣어 보내므로 `CompressedImage`의 stamp는 같은
  frame의 LiDAR, TF와 맞습니다. frame_id는 `<role>/<camera>/optical`입니다.
- 끊김: 수신 노드와 브리지는 2초마다 다시 연결합니다. 원격 PC가 느리면 mux는 오래된 프레임부터 버리고 tick은
  기다리지 않습니다. `/tf_static`은 새 클라이언트가 붙을 때마다 다시 보냅니다.
- 포트: CARLA PC는 8554(RTSP)와 8555(mux)만 원격 PC에 열고 2001은 막아도 됩니다(`sudo ufw deny 2001/tcp`).
  `rtsp.port`, `mux.port`가 `port`, `port+1`, `port+2`, `tm_port`와 같으면 시작할 때 오류로 종료합니다.
- 필요 패키지: GStreamer(`python3-gi`, `gstreamer1.0-plugins-base/good/bad/ugly`, `gstreamer1.0-libav`,
  `gstreamer1.0-rtsp`). Docker 이미지에는 들어 있습니다. depth, semantic 카메라는 H.264로 보내지 않고 항상
  `Image`로 발행합니다.

파라미터(`publish_image`, `rtsp.*`, `mux.*`, 수신 노드)는 [config 설정](docs/config.md#카메라와-센서-전송-rtsp-mux)을
보세요.

## CARLA 0.10.0 / 1.0

CARLA 0.10.0과 1.0([quickstart](https://carla-ue5.readthedocs.io/en/latest/start_quickstart/))은 Unreal
Engine 5 기반입니다(1.0은 UE5.8). 코드는 `kiapi_carla_bridge.carla_010`(`bridge`, `gui`, `tool`)에 있고,
실행 파일 이름 끝에 `_010`이 붙습니다(`carla_simple_bridge_node_010`,
`carla_simple_tracking_camera_010`, `carla_net_check_010`, `carla_vehicle_info_010`,
`carla_accel_map_010`, `carla_steer_map_010`, `carla_lidar_calibrate_010`). `carla_simple_teleop`은 ROS
메시지만 발행하므로 UE4/UE5에서 같이 씁니다. launch `version:=010`은 이 UE5 코드 경로입니다.

### Python 클라이언트 교체

1.0 / 0.10.0 클라이언트는 PyPI에 없습니다(PyPI의 `carla`는 0.9.x 전용). 서버 패키지의
`PythonAPI/carla/dist/`에 있는 wheel 하나만 있으면 되고, Python 버전 태그가 맞아야 합니다
(ROS 2 Humble: `cp310`). 모두 `carla`로 import되므로 `~/.local`에는 한 버전만 설치되고,
스크립트를 실행하면 pip이 기존 버전을 지우고 교체합니다.

```bash
# CARLA 1.0 (서버와 같은 wheel)
scp <user>@192.168.13.7:<CARLA_ROOT>/PythonAPI/carla/dist/carla-1.0-cp310-*.whl .
src/kiapi_carla_bridge/scripts/install_carla_client.sh 1.0 ./carla-1.0-cp310-*.whl

# CARLA 0.10.0
src/kiapi_carla_bridge/scripts/install_carla_client.sh 0.10.0 ./carla-0.10.0-cp310-*.whl

# 0.9.16으로 되돌리기
src/kiapi_carla_bridge/scripts/install_carla_client.sh 0.9.16
```

설치 후에는 `$(ros2 pkg prefix kiapi_carla_bridge)/share/kiapi_carla_bridge/scripts/`에서도 실행할
수 있습니다. `_010` 실행 파일은 클라이언트가 0.10.x 또는 1.x가 아니면 시작하지 않습니다. 버전이
다른 클라이언트로 접속하면 `get_world()`에서 `std::bad_alloc` / `bad_array_new_length`로 프로세스가
죽기 때문입니다.

### 0.9.16과 다른 점

- 맵: 사용 중인 서버 패키지에는 `Town10HD_Opt`과 `Mine_01`, 그리고 직접 추가한 `KIAPI` 맵이 있습니다.
  `010/mkz/wired.yaml`은 `Town10HD_Opt`을, 기본 `010/ioniq5/default.yaml`과 `mkz/default.yaml`은
  `KIAPI`를 씁니다. `Town10HD_Opt`으로 되돌리려면 `town:=Town10HD_Opt`을
  지정하고 config의 `spawn_point_index`를 바꾸세요(주석에 `Town10HD_Opt`용 값 2가 있습니다).
- 차량: 4륜 11종입니다(`vehicle.` + `ambulance.ford`, `carlacola.actors`, `dodge.charger`,
  `dodgecop.charger`, `firetruck.actors`, `fuso.mitsubishi`, `lincoln.mkz`, `mini.cooper`,
  `nissan.patrol`, `sprinter.mercedes`, `taxi.ford`). `vehicle.tesla.model3`가 없어 기본
  `vehicle_filter`는 `vehicle.lincoln.mkz`입니다.
- 보행자: walker blueprint 37종과 `controller.ai.walker`가 있습니다. `config/010/`의 config는
  `num_walkers: 0`이므로 필요하면 `num_walkers:=20`처럼 지정합니다. 서버에 맞는 blueprint가 없으면
  NPC 스폰을 경고와 함께 건너뜁니다.
- 차량 물리(Chaos):
  - 바퀴 위치(`WheelPhysicsControl.location`)는 모두 0이고, `get_wheel_steer_angle()`은 항상 0입니다.
  - 바퀴 반경과 폭은 `wheel_radius`, `wheel_width` [cm]입니다.
  - 조향은 `steer`의 제곱에 비례하고, 정지 출발에 throttle 약 0.25 이상이 필요합니다.
  - 아래 두 측정 도구를 참고하세요.
- Python API:
  - `get_world()` 직후 첫 `world.get_actors()`가 빈 목록일 수 있습니다.
  - 스폰 직후 첫 tick 전까지 `get_location()`이 (0, 0)입니다.
  - `Transform.inverse_transform`이 없습니다(`get_inverse_matrix` 사용).
- 날씨는 고정이고, semantic segmentation은 Nanite 메시만 지원합니다.
- 서버 실행 파일은 `CarlaUnreal.sh`입니다. 클라이언트는 2000(RPC)과 2001(센서 스트리밍)만 씁니다.
  2002는 서버 내부의 multi-GPU용입니다.

### Autoware와 함께 쓰기

Autoware 컨테이너(`autoware_universe`)에서 `autoware_carla_v0_10_0.launch.xml`을 실행하면,
`carla_v0_10_0_lincoln_mkz_vehicle_launch` 패키지의 `carla_vehicle_interface` 노드가 이 브리지의 토픽을
그대로 씁니다. 그래서 별도 어댑터가 필요 없습니다.

- 제어 명령: Autoware `/control/command/actuation_cmd`(`raw_vehicle_cmd_converter`의 페달 값과 조향각)를
  `CarlaEgoVehicleControl`로 바꿔 `/carla/ego_vehicle/vehicle_control_cmd`에 보냅니다. 브리지는 다음
  tick에 `apply_control`로 적용합니다.
- 차량 상태: `/carla/ego_vehicle/odometry`와 `vehicle_status`로 Autoware의 `/vehicle/status/*`를
  발행합니다. 조향 상태는 `vehicle_status`의 `control.steer`에서 역산합니다.
- 확인: `ros2 topic info -v /carla/ego_vehicle/vehicle_control_cmd`의 발행자가 `carla_vehicle_interface`
  하나여야 합니다. `/carla/ego_vehicle/vehicle_status`의 `control`에는 실제로 적용된 값이 나옵니다.

`autoware_carla_interface`(`carla_ros.py`)는 다른 경로입니다. `e2e_simulator.launch.xml`에서 쓰고, CARLA
Python API로 차량에 직접 붙습니다. 이 브리지와 함께 띄우면 같은 차량에 명령을 보내는 경로가 둘이 되므로
같이 쓰지 않습니다.

MKZ 패키지에는 0.10.0 MKZ에 맞춘 다음 값이 들어 있습니다.

| 항목 | MKZ 패키지 설정 | 측정 도구 |
|---|---|---|
| `vehicle_info.param.yaml` | 치수, `max_steer_angle: 0.977` (56°) | `carla_vehicle_info_010` |
| `config/accel_map.csv`, `brake_map.csv` | 0.10.0 MKZ 측정값 (정지 출발 throttle 약 0.25 이상) | `carla_accel_map_010` |
| 조향 변환 (`carla_vehicle_interface.param.yaml`) | `steer = sign(δ) sqrt(abs(δ) / 56°)` (`max_wheel_angle_deg: 56.0`, `steer_exponent: 2.0`), 속도 무관 | `carla_vehicle_info_010` |

브리지 동기 모드의 시뮬레이션 속도는 서버 부하와 네트워크에 따라 실시간보다 느릴 수 있습니다.
Autoware는 `/clock`(sim time)을 따르므로 동작은 같지만, 화면에서는 느리게 보입니다.

### 차량 파라미터 측정 (`carla_vehicle_info_010`)

0.10.0(Chaos)은 바퀴 위치(`WheelPhysicsControl.location`)를 모두 0으로, `get_wheel_steer_angle()`을
항상 0으로 반환합니다. 그래서 이 도구는 차량을 하나 스폰해 bounding box와 physics control을 읽고,
`--steer` 값마다 저속 원운동을 시켜 뒤 차축 기준 회전 반경(`속도 / yaw rate`)과 뒤 차축 위치(측면 속도가
0인 지점)를 측정합니다. 앞바퀴 각도는 `atan(wheel_base / R)`로 계산합니다. 휠베이스와 윤거는 측정할 수
없어 실제 Lincoln MKZ 값(2.850 m, 1.601 m)을 기본값으로 씁니다. 결과는 Autoware
`vehicle_info.param.yaml` 형식으로 출력합니다. 스폰 지점 주변에 반경 약 12 m의 빈 공간이 필요하고,
충돌하면 `--spawn-index`를 바꾸라고 알려 줍니다. 측정이 끝나면 차량을 제거합니다.

```bash
ros2 run kiapi_carla_bridge carla_vehicle_info_010 --output mkz_vehicle_info.param.yaml
ros2 run kiapi_carla_bridge carla_vehicle_info_010 --steer 0.25 0.5 1.0
ros2 run kiapi_carla_bridge carla_vehicle_info_010 --filter vehicle.mini.cooper --wheel-base 2.495 --wheel-tread 1.485
```

`vehicle.lincoln.mkz` 측정값: 뒤 차축은 actor 원점에서 x = -1.51 m. 조향 응답은 `steer`의 제곱에
비례합니다 (앞바퀴 등가각, wheel_base 2.85 m 가정).

| steer | 속도 | 회전 반경 (뒤 차축) | 앞바퀴 등가각 |
|---|---|---|---|
| 0.25 | 7.6 km/h | 46.4 m | 3.5° |
| 0.5 | 7.2 km/h | 11.4 m | 14.0° |
| 0.5 | 14.1 km/h | 12.2 m | 13.1° |
| 0.75 | 6.4 km/h | 4.7 m | 31.4° |
| 1.0 | 4.7 km/h | 1.7 m | 59.2° |
| 1.0 | 9.8 km/h | 2.0 m | 55.4° |

15 km/h 이하에서는 `앞바퀴 각 ≈ 56° x steer²` (역변환 `steer = sign(δ) sqrt(|δ| / 56°)`)가 약 6% 이내로
맞습니다. physics의 `max_steer_angle`(70°)과 `steering_curve`를 km/h 기준으로 선형 보간한 값과는 맞지
않습니다(예: steer 0.5, 7.6 km/h에서 21.7° 예상, 14.0° 측정). 속도에 따른 감소는 표보다 훨씬 작습니다.

### accel/brake map 측정 (`carla_accel_map_010`)

Autoware `raw_vehicle_cmd_converter`의 `accel_map.csv`와 `brake_map.csv`를 0.10.0 차량에서 측정합니다.
0.9.x용 맵을 쓰면 0.10.0 MKZ가 정지 상태에서 출발하지 못합니다(throttle 약 0.25 이상 필요).

```bash
ros2 run kiapi_carla_bridge carla_accel_map_010 --output-dir ~/mkz_010_maps
```

CSV 형식, 옵션, 측정 방법, MKZ 측정 결과, Autoware에 반영하는 법은
[accel/brake map 설정](docs/accel_brake_map.md)을 보세요.

### 고속 조향 측정 (`carla_steer_map_010`)

`carla_vehicle_info_010`의 원운동은 저속용입니다. 빠를수록 반경이 커져 빈 공간이 모자랍니다. 이 도구는
원형 트랙(KIAPI 원선회로)에서 정반경 시험을 합니다. `--spawn-point`의 차선으로 링 중심을 맞추고, 링의
주행 차선마다 `--speeds`의 속도로 원을 따라 돌다가, yaw rate가 안정되면 평균 `steer`, 속도, yaw rate를
기록합니다. 횡가속도가 `--max-lat-accel`을 넘는 속도는 건너뜁니다.

각 점에서 `ratio = atan(wheel_base / R) / (full × steer²)`를 계산합니다. `R = 속도 / yaw rate`이고
`full`은 `--full-steer-deg`(`carla_vehicle_interface`의 `max_wheel_angle_deg`)입니다. 이 값은
`carla_vehicle_interface.param.yaml`의 `steering_curve_ratio`에 그대로 넣는 값입니다. CARLA의 속도별
조향 감소와 차량 언더스티어가 합쳐진 값입니다. 정상 원선회에서는 언더스티어 각(`K v² / R`)도 `1 / R`에
비례하므로 반경을 바꿔도 둘을 나눌 수 없습니다.

테스트 차량이 링을 계속 돌기 때문에 먼저 브리지를 끕니다. 링 위에 다른 차량이 있으면 시작하지 않습니다.
월드가 비동기면 `--fixed-delta`(기본 0.05 s, 브리지의 `fixed_delta_seconds`)로 직접 tick하고, 끝나면
설정을 되돌립니다.

```bash
ros2 run kiapi_carla_bridge carla_steer_map_010 --filter vehicle.kiapi.ioniq5 \
  --wheel-base 3.0 --rear-axle-x -1.484 --full-steer-deg 26 \
  --spawn-point "1264.77,-197.23,7.81,0.09,-0.02,124.32" \
  --speeds 10 15 20 30 40 50 60 70 80 --max-lat-accel 6.5 --output-dir ~/ioniq5_010_maps/steer_ring
```

`vehicle.kiapi.ioniq5` 측정 결과(KIAPI 원선회로, 차선 반경 47.4~79.6 m): 같은 속도에서는 모든 차선이
0.01 이내로 같아, ratio는 속도에만 의존합니다.

| 속도 | 10 km/h | 20.7 km/h | 30.4 km/h | 40.5 km/h | 50.4 km/h | 60.4 km/h | 70.3 km/h | 80.5 km/h |
|---|---|---|---|---|---|---|---|---|
| ratio | 0.954 | 0.887 | 0.827 | 0.761 | 0.706 | 0.643 | 0.585 | 0.518 |

60 km/h에서 Autoware가 요청한 타이어각을 내려면 저속보다 steer²가 약 1.5배 커야 합니다.

### LiDAR 보정 (`carla_lidar_calibrate_010`)

실차 rosbag의 point cloud로 지면 평면을 맞춰 LiDAR 장착 자세와 채널 고도각 표를 구하고, config의
`spawn_point`와 `channel_angles`를 바꿉니다(`--write`, 주석 유지). `live`는 브리지가 발행하는 LiDAR를 보정
파일과 비교합니다. ioniq5 결과와 사용법은 [config 문서](docs/config.md#ioniq5-lidar-보정-rosbag)에 있습니다.

```bash
ros2 run kiapi_carla_bridge carla_lidar_calibrate_010 bag reference/ioniq5/rosbag/case_* \
  --config config/010/ioniq5/wired.yaml --write --output config/010/ioniq5/ioniq5_lidar_calibration.yaml
ros2 run kiapi_carla_bridge carla_lidar_calibrate_010 live /carla/ego_vehicle/lidar \
  --reference config/010/ioniq5/ioniq5_lidar_calibration.yaml --density
```

## 패키지 구성

```
kiapi_carla_bridge/    CARLA 버전 / 역할(bridge, teleoperation, autoware, gui, tool) / 코드
  carla_916/           CARLA 0.9.16 (kiapi_carla_bridge.carla_916)
    bridge/            ROS 노드: 브리지와 함께 도는 것
      bridge_node.py   메인 노드: 연결, tick 루프, 차량, 제어, TF (carla_simple_bridge_node)
      sensors.py       센서 래퍼와 CARLA -> ROS 변환
      traffic.py       NPC 차량과 보행자 (Traffic Manager)
      tracking_camera.py  spectator 트래킹 카메라 (carla_simple_tracking_camera)
    tool/
      teleop_node.py   키보드 teleop (carla_simple_teleop, 두 버전 공용)
      net_check.py     네트워크 / 처리량 점검 (carla_net_check)
  carla_010/           CARLA 0.10.0 / 1.0 UE5 (kiapi_carla_bridge.carla_010)
    bridge/            bridge_node.py, sensors.py, traffic.py, tracking_camera.py: carla_916/bridge와 같은 역할
                       (carla_simple_bridge_node_010, carla_simple_tracking_camera_010)
      traffic_params.py  NPC/TM 행동 파라미터와 role_name 필터 (브리지 Traffic, GUI 트래픽 탭 공용)
      view_params.py   시점 파라미터 기본값과 검증 (트래킹 카메라, teleop 표시, GUI 공용)
      external_pose.py mode.transform subscribe: Autoware kinematic_state / teleop display_out -> CARLA pose
      rtsp_publisher.py  rtsp.enable: 카메라 BGRA -> H.264 (x264enc) -> MediaMTX (GStreamer)
      h264_sei.py      H.264 SEI에 CARLA stamp 넣기/읽기 (carla import 없음)
      sensor_mux.py    TCP sensor mux: 서버(브리지), 클라이언트(원격), DDS/mux 겸용 publisher
      rtsp_stream_node.py  원격 PC: RTSP -> CompressedImage, mux -> DDS, 제어 역방향 (carla_rtsp_stream_010)
    teleoperation/
      display_node.py    /server/display_out을 CARLA에 표시 (carla_teleop_display_010)
      display_config.py  표시 설정 파일(표시 항목, ID별 차량 모델, 인프라 카메라) 읽기와 검증
    autoware/
      display_node.py    Autoware ego, tracking 장애물, trajectory를 CARLA에 표시 (carla_autoware_display_010)
      display_config.py  표시 설정 파일(표시 항목, ego 모델, 분류별 blueprint와 색) 읽기와 검증
    gui/
      spawn_pose_gui.py  HD 맵 SHP 위에서 ego 포즈 선택, 순간이동, 스폰, 실행·트래픽·날씨 탭 (carla_gui, ROS 불필요)
      process_runner.py  실행 탭의 명령 실행/종료, 로그, 외부 프로세스 탐지 (pty, psutil)
      time_weather.py    시간·날씨 탭의 날씨 파라미터, 프리셋, 날짜/시각 -> 태양 고도/방위각
      traffic_control.py 트래픽 탭용 TM 속도 UI 변환 등 (traffic_params 재수출)
    tool/
      net_check.py     네트워크 / 처리량 점검 (carla_net_check_010)
      vehicle_info.py  차량 치수, 뒤 차축, 조향 응답 측정 (carla_vehicle_info_010)
      accel_map.py     Autoware accel/brake map 측정 (carla_accel_map_010)
      steer_map.py     원형 트랙 정반경 시험으로 속도별 조향 비율 측정 (carla_steer_map_010)
      lidar_calibrate.py  실차 rosbag으로 LiDAR 장착 자세·채널 표 보정, 브리지 LiDAR 비교 (carla_lidar_calibrate_010)
  geo.py               위경도 -> UTM / OSM 맵 pose 변환 (mode.publish gnss, osm_based_gnss, truth_utm,
                       osm_based_truth, 두 버전 공용)와 그 역변환 Autoware map -> CARLA (MapToCarla)
  modes.py             config mode 묶음 읽기와 검증: operation, transform, publish, subscribe (두 버전 공용)
config/
  010/               <vehicle>/{default,wifi,wired,...}.yaml (UE5 0.10.0/1.0; 기본 default=센서 없음),
                     ioniq5/wired_rtsp_broadcast.yaml (CARLA PC broadcast), ioniq5/wireless_rtsp_stream.yaml (원격 stream)
  916/               wired_model3.yaml, wifi_model3.yaml (0.9.16)
  teleoperation/     teleop_display.yaml (표시 항목, object_models, ID별 차량 모델, 인프라 카메라)
  autoware/          autoware_display.yaml (Autoware 표시 항목, ego 모델, 분류별 blueprint와 색)
  osm/kiapi_260107/  KIAPI lanelet2 맵, map_projector_info.yaml (mode.publish osm_based_*,
                     mode.subscribe autoware와 Autoware 표시의 map_frame osm)
maps/              정밀도로지도 HD 맵 SHP (KIAPI 주행시험장, 대구, 고속국도; carla_gui),
                   *.shp, *.shx, *.dbf, *.prj, *.cpg만 설치
launch/            kiapi_carla_bridge.launch.xml, kiapi_carla_teleop.launch.xml, kiapi_carla_tracking_camera.launch.xml,
                   kiapi_carla_teleop_display.launch.xml, kiapi_carla_autoware_display.launch.xml,
                   kiapi_carla_rtsp_stream.launch.xml
scripts/           install_carla_client.sh (carla Python 클라이언트 교체),
                   carla_gui.sh (ROS 없이 소스 트리에서 carla_gui 실행),
                   docker_* (Docker 이미지): docker_run_compose.sh,
                   docker_rtsp_broadcast.sh (MediaMTX만; broadcast 브리지는 launch로),
                   docker_rtsp_stream.sh (stream 명령 안내),
                   run_* (로컬 colcon): run_rtsp_broadcast.sh, run_rtsp_stream.sh
Dockerfile         이미지 kiapi/carla_bridge (ROS 2 Humble, carla 클라이언트, carla_msgs, carla_common,
                   display_info_msgs, autoware_perception_msgs, autoware_planning_msgs)
docker/            compose.yaml (bridge, mediamtx), mediamtx.yml, entrypoint.sh, cyclonedds.xml,
                   carla-1.0 / 0.10.0 wheel (직접 복사)
docs/              config.md, localization_modes.md, accel_brake_map.md, network_check.md, guest_mode.md
CMakeLists.txt     ament_cmake 빌드: Python 패키지(ament_python_install_package), 실행 파일 래퍼
                   (lib/kiapi_carla_bridge), launch, config 설치
```

실행 파일은 `CMakeLists.txt`의 `KIAPI_CARLA_EXECUTABLES` 목록(`<이름>=<main()이 있는 모듈>`)에서
생성됩니다. 실행 파일을 추가하려면 이 목록에 한 줄을 넣고 다시 빌드하세요.
