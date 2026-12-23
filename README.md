# kiapi_carla_bridge

## 1. Introduction

원격 CARLA 1.0 / 0.10.0(UE5) 또는 0.9.16 서버용 최소 ROS 2 Humble 브리지입니다. launch 인자
`version`(기본값 `010`)으로 UE5 코드 경로를 고릅니다. 자세한 API·물리 차이는
[CARLA 0.10.0 / 1.0](docs/carla_010.md)을 보세요.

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

## 2. Installation

| 항목 | 빌드 | 실행 |
|---|---|---|
| ROS 2 Humble (Ubuntu 22.04, Python 3.10) | 필요 | 필요 |
| `carla_msgs`, `carla_common` (같은 워크스페이스의 `ros-bridge`) | 필요 | 필요 |
| `python3-numpy`, `python3-transforms3d`, `python3-pyproj`, `python3-yaml` | | 필요 |
| 서버와 같은 버전의 `carla` Python 클라이언트 (1.0 / 0.10.0은 wheel) | | 필요 |
| 서버로의 네트워크: TCP `port`(RPC, **2000**), `port + 1`(센서 스트리밍, **2001**), NPC 시 `tm_port`(8000) | | 필요 |
| GStreamer + MediaMTX ([네트워크 연결](#3-network-connection) / [publish(rtsp)](#4b-publish-rtsp)만) | | 필요 |
| `autoware_perception_msgs`, `autoware_planning_msgs` ([Autoware 표시](docs/autoware_display.md)만) | | 필요 |

빌드는 `carla` 모듈을 import하지 않으므로 클라이언트 없이도 됩니다. **브리지를 실행하려면**
서버와 같은 버전의 `carla` 클라이언트가 반드시 필요합니다.

### 2.a. colcon build

1. ROS 2 Humble과 빌드 도구를 설치합니다.

   ```bash
   sudo apt install ros-humble-desktop python3-colcon-common-extensions python3-rosdep \
     ros-humble-point-cloud-transport-py ros-humble-point-cloud-transport-plugins
   ```

2. 워크스페이스에 `ros-bridge`와 이 패키지를 둡니다. `build/`, `install/`은 절대 경로 symlink가
   들어 있어 다른 PC에서는 깨지므로 복사하지 않습니다.

   ```bash
   mkdir -p ~/3rdparty/carla/carla_ws/src && cd ~/3rdparty/carla/carla_ws/src
   git clone https://github.com/carla-simulator/ros-bridge.git
   # kiapi_carla_bridge/ 복사 (scp, rsync 등)
   ```

3. 의존성을 설치합니다.

   ```bash
   cd ~/3rdparty/carla/carla_ws
   source /opt/ros/humble/setup.bash
   sudo rosdep init 2>/dev/null; rosdep update
   rosdep install --from-paths src/kiapi_carla_bridge src/ros-bridge/carla_msgs src/ros-bridge/carla_common \
     --ignore-src -y
   ```

4. 빌드합니다. `--packages-up-to`는 `carla_msgs`, `carla_common`, `kiapi_carla_bridge`만 빌드합니다.

   ```bash
   colcon build --symlink-install --packages-up-to kiapi_carla_bridge
   source install/setup.bash
   ros2 pkg executables kiapi_carla_bridge
   ```

   다시 빌드:

   ```bash
   colcon build --symlink-install --packages-select kiapi_carla_bridge
   source install/setup.bash
   ```

   예전 `ament_python` 빌드가 남아 있으면 먼저
   `rm -rf build/kiapi_carla_bridge install/kiapi_carla_bridge`로 지우고 빌드하세요.

5. 실행 전에 carla 클라이언트를 설치합니다. UE5(1.0 / 0.10.0)는 wheel 파일로 설치합니다.

   ```bash
   # CARLA 1.0 (권장)
   scp <user>@<host>:<경로>/carla-1.0-cp310-cp310-linux_x86_64.whl .
   src/kiapi_carla_bridge/scripts/install_carla_client.sh 1.0 ./carla-1.0-cp310-cp310-linux_x86_64.whl

   # CARLA 0.10.0
   src/kiapi_carla_bridge/scripts/install_carla_client.sh 0.10.0 ./carla-0.10.0-cp310-cp310-linux_x86_64.whl

   # CARLA 0.9.16 (PyPI, wheel 불필요)
   src/kiapi_carla_bridge/scripts/install_carla_client.sh 0.9.16
   ```

   클라이언트는 `~/.local`에 한 버전만 설치됩니다. 교체·주의사항은
   [Python 클라이언트 교체](docs/carla_010.md#python-클라이언트-교체)를 보세요.

6. 연결을 확인하고 실행합니다. config의 `host`가 서버와 다르면 `host:=`로 덮어씁니다.

   ```bash
   ros2 run kiapi_carla_bridge carla_net_check_010
   ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml
   ```

### 2.b. docker

이미지 `kiapi/carla_bridge:1.4.1`(약 1.5 GB)에는 ROS 2 Humble, carla 클라이언트,
`carla_msgs`/`carla_common`, `display_info_msgs`, Autoware 메시지, 이 패키지가 들어 있습니다.
1.0 / 0.10.0 wheel을 `docker/`에 먼저 복사합니다. `display_info_msgs`는 옆 폴더
`carla_ws/src/display_info_msgs`를 추가 빌드 컨텍스트로 넣습니다(compose가 자동 지정).

```bash
cd ~/3rdparty/carla/carla_ws/src/kiapi_carla_bridge
cp <CARLA_1.0>/PythonAPI/carla/dist/carla-1.0-cp310-cp310-linux_x86_64.whl docker/
scripts/docker_run_compose.sh build
# 또는: docker compose -f docker/compose.yaml build
# CARLA_VERSION=0.9.16 scripts/docker_run_compose.sh build
```

- `network_mode: host`, `ipc: host` — CARLA 포트와 ROS 2 토픽을 호스트와 공유합니다.
- RMW는 `rmw_cyclonedds_cpp`입니다. `ROS_DOMAIN_ID`는 호스트 값을 따릅니다.
- GUI(`gui:=true` / `carla_gui`)는 호스트 X가 필요하므로 `xhost +local:docker`가 필요합니다
  (`docker_run_compose.sh`가 GUI 명령에서 처리).
- 이미지 클라이언트 버전과 다른 서버에는 연결할 수 없습니다(UE5 이미지로 `version:=916` 불가).

## 3. Network connection

브리지가 CARLA·원격 PC와 맺는 TCP/RTSP 경로입니다. 실행 모드별 쓰임은
[4. Running modes](#4-running-modes)를 보세요.

| 링크 | 포트 | 설명 |
|---|---|---|
| CARLA RPC | **2000** | GUI Connection: CARLA host/port → Connect |
| CARLA 센서 스트림 | **2001** (`port+1`) | Bridge role **CARLA client control**; Remote Connection 시 loopback만 |
| Traffic Manager | **8000** (`tm_port`) | NPC 시 |
| RTSP (MediaMTX) | **8554** | Bridge role **Remote Connection** (85xx) |
| sensor mux small | **8555** | `/clock`, TF, IMU, GNSS, odom, status, CameraInfo + control uplink |
| sensor mux lidar | **8556** | PointCloud2 / CompressedPointCloud2 |

GUI **Connection** 탭:

| 항목 | 값 | 설명 |
|---|---|---|
| **Bridge role** | **CARLA client control** / **Remote Connection** | Case A vs 85xx |
| **Mode** | **server** / **client** | Remote Connection만. 이 PC 기준 listen / dial |
| **CARLA client IP** / **Server host IP** | Mode=client일 때 | CARLA N→CARLA client LAN IP; CARLA Y→원격 공인 IP |
| **CARLA running** | **Y** / **N** | 이 PC에서 bridge를 띄울지. N이면 bridge 거부·stream만 |

### Case A — 기본 (같은 LAN): CARLA client control

다른 PC가 CARLA 서버에 클라이언트(2000/2001)로 붙습니다. **Remote Connection 불필요.**

| PC | Bridge role | Mode | CARLA running | CARLA host | 실행 |
|---|---|---|---|---|---|
| CARLA 시뮬 | — | — | — | — | CARLA 서버만 |
| **다른 PC** | **CARLA client control** | — | (항상 Y) | CARLA IP | Connect + **bridge** (DDS) |

### Case B — NAT (사설 CARLA → 공인 원격): Remote Connection

CARLA `192.168.x.x` → 원격 공인 IP는 가능, 반대 inbound 불가. **원격=server, CARLA=client.**

| PC | Bridge role | Mode | dial IP | CARLA running | 실행 |
|---|---|---|---|---|---|
| **원격** | Remote Connection | **server** | — | **N** | MediaMTX + **RTSP stream** (listen) |
| **CARLA** | Remote Connection | **client** | Server host=원격 공인 IP | **Y** | **bridge** dial → 원격 85xx |

### Case C — 같은 LAN + 85xx (2001 부담 시): Remote Connection

양방향 가능. 권장: CARLA PC=server, 다른 PC=client.

| PC | Bridge role | Mode | dial IP | CARLA running | 실행 |
|---|---|---|---|---|---|
| **CARLA** | Remote Connection | **server** | — | **Y** | MediaMTX + **bridge** (listen) |
| **다른 PC** | Remote Connection | **client** | **CARLA client IP**=CARLA LAN | **N** | **RTSP stream** (dial) |

```mermaid
flowchart LR
  subgraph caseA [CaseA_LAN_default]
    O1[other_PC_client_control] -->|2000_2001| C1[CARLA_server]
  end
  subgraph caseB [CaseB_NAT]
    C2[CARLA_mode_client] -->|85xx_dial| R2[remote_mode_server]
  end
  subgraph caseC [CaseC_LAN_rtsp]
    O3[other_mode_client] -->|85xx_dial| C3[CARLA_mode_server]
  end
```

### Mode `server` / `client` (이 PC 기준)

Remote Connection에서만. launch 파라미터 이름은 `listen` / `connect`를 유지합니다.

| Mode | 의미 | launch |
|---|---|---|
| **server** | open port (listen 8554/8555/8556, MediaMTX 로컬) | `mux_mode:=listen` |
| **client** | CARLA client IP(또는 Case B Server host)로 dial | `mux_mode:=connect` + `mux_host` / `host:=` |

### 3.a. publish(bridge) — DDS

CARLA PC(또는 같은 LAN)에서 브리지가 **2000/2001**로 서버에 붙고, ROS 토픽은 DDS로 소비합니다.
원격에 raw **2001**을 열면 `ioniq5/wired` 기준 약 2630 Mbit/s가 필요합니다.
GUI: Case A — Bridge role **CARLA client control**.

### 3.b. publish(rtsp) — broadcast / stream

**2001은 CARLA PC loopback**에 두고, 원격으로는 RTSP+mux만 보냅니다. 호스트 사이 DDS 없음.
GUI: Case B/C — Bridge role **Remote Connection**.

| 역할 | config | 동작 |
|---|---|---|
| **broadcast** | `ioniq5/wired_rtsp_broadcast` | RGB → RTSP; mux small/lidar; control uplink |
| **stream** | `ioniq5/wireless_rtsp_stream` | RTSP/mux → 로컬 DDS; control → small mux |

Launch override: `mux_mode`, `mux_host`, `rtsp_url_host` (브리지);
`mux_mode`, `mux_bind`, `rtsp_host` (stream). 파라미터 표는
[config — RTSP/mux](docs/config.md#카메라와-센서-전송-rtsp-mux), 대역폭은
[네트워크 점검](docs/network_check.md)을 보세요.

LiDAR 압축: `mux.lidar_transport` (`raw` / `zstd` / `draco`).
`sudo apt install ros-humble-point-cloud-transport-py ros-humble-zstd-point-cloud-transport ros-humble-draco-point-cloud-transport`
(또는 `ros-humble-point-cloud-transport-plugins`).

## 4. Running modes

| 모드 | 방향 | 포트 / 경로 | 핵심 |
|---|---|---|---|
| **a. publish(bridge)** | CARLA → ROS, cmd → CARLA | RPC **2000**, 센서 **2001** | `transform_mode:=publish`(기본). 맵/ego/센서 스폰, 브리지 tick |
| **b. publish(rtsp)** | CARLA PC broadcast → 원격 stream | 2001은 loopback; **8554**/ **8555**/ **8556** | `wired_rtsp_broadcast` + `kiapi_carla_rtsp_stream` → [3.b](#3b-publishrtsp--broadcast--stream) |
| **c. subscribe(teleoperation)** | `/server/display_out` → ego pose | 2000 | `transform_mode:=subscribe subscribe_source:=teleop` |
| **d. subscribe(autoware)** | `/localization/kinematic_state` → ego | 2000 | `transform_mode:=subscribe subscribe_source:=autoware` |

`mode.operation`(`own` / `attach` / `passive_attach` / `guest`)은 tick과 차량을 누가 맡는지 정하며,
transform 모드와 독립적으로 조합됩니다. `guest`는 [게스트 모드](docs/guest_mode.md)를 보세요.

표시만 하는 노드(`carla_teleop_display_010`, `carla_autoware_display_010`)는 센서·tick이 없고
브리지 subscribe와 별개입니다 → [teleop 표시](docs/teleop_display.md),
[Autoware 표시](docs/autoware_display.md).

### 4.a. publish (bridge)

기본 경로입니다. ego pose는 CARLA 물리, odometry/TF를 발행하고 `vehicle_control_cmd`를 적용합니다.
센서 스트림은 TCP **2001**(`port + 1`)로 받습니다. DDS로 원격 ROS 노드와 직접 통신합니다.

ego pose TF 방식은 `publish_mode`(`mode.publish.select`)로 고릅니다 →
[로컬라이제이션 모드](docs/localization_modes.md).
`evaluate`는 로컬라이제이션 평가용입니다. 브리지는 `map` → `truth`와 `map` → `gnss`를 발행하고,
`map` → `ego_vehicle`은 로컬라이제이션이 발행합니다. truth 좌표계는 `truth_source`로 고릅니다.

### 4.b. publish (rtsp)

네트워크·방향·포트는 [3. Network connection](#3-network-connection)을 보세요. 실행 예는
[5. Usage](#5-usage-with-running-modes)입니다.

### 4.c. subscribe (teleoperation)

`transform_mode:=subscribe` + `subscribe_source:=teleop`: 물리 끔, tick마다
`/server/display_out`의 `vehicle_id` pose로 `set_transform`. 센서는 발행하고
odometry/TF/`vehicle_control_cmd`는 하지 않습니다.

표시만 필요하면 [teleop 표시](docs/teleop_display.md)를 쓰세요(센서 없음, tick 안 함).

### 4.d. subscribe (autoware)

`transform_mode:=subscribe` + `subscribe_source:=autoware`(기본):
`/localization/kinematic_state`로 CARLA ego를 옮기고 센서만 발행합니다(실차 pose 센서 시뮬).

표시만 필요하면 [Autoware 표시](docs/autoware_display.md)를 쓰세요.
Autoware `carla_vehicle_interface` 연동은 [Autoware와 함께 쓰기](docs/carla_010.md#autoware와-함께-쓰기)를
보세요.

## 5. Usage with running modes

공통 launch 인자(`kiapi_carla_bridge.launch.xml`):

| 인자 | 기본값 | 설명 |
|---|---|---|
| `version` | `010` | `010`=UE5 1.0/0.10.0, `916`=0.9.16. 클라이언트와 일치 필수 |
| `network` | `default`(010) / `wifi`(916) | config stem: `default`, `wifi`, `wired`, `wired_rtsp_broadcast`, … |
| `vehicle` | `ioniq5`(010) / `model3`(916) | `config/010/<vehicle>/` |
| `transform_mode` | config (`publish`) | `publish`, `subscribe`(010), `none` |
| `subscribe_source` | config (`autoware`) | `autoware`, `teleop` |
| `vehicle_id` | config (`1`) | teleop 따라갈 ID |
| `host`, `port` | config | CARLA RPC (스트리밍은 `port+1`) |
| `gui` | `false` | 스폰 포즈 GUI (`010`만) → [GUI](docs/spawn_pose_gui.md) |
| `operation_mode` | config (`own`) | `own`, `attach`, `passive_attach`, `guest` |

config 경로·전체 파라미터는 [config 설정](docs/config.md)을 보세요.

### 5.a. scripts for colcon workspace

전제: `source ~/3rdparty/carla/carla_ws/install/setup.bash`. 패키지 루트는
`~/3rdparty/carla/carla_ws/src/kiapi_carla_bridge`입니다.

**publish (bridge)**

```bash
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml network:=wired vehicle:=mkz
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml host:=192.168.13.7
scripts/carla_gui.sh                    # ROS/빌드 없이 GUI (실행 탭만 ws source)
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml gui:=true
```

**publish (rtsp)** — GUI Bridge role `Remote Connection`. Case C(LAN): CARLA=server, 원격=client.
Case B(NAT): 원격=server + stream listen; CARLA=client + bridge dial.

```bash
# Case C — CARLA PC (Mode server, CARLA Y)
scripts/run_rtsp_broadcast.sh           # MediaMTX + 브리지 + GUI
scripts/run_rtsp_broadcast.sh --no-gui

# Case C — 다른 PC (Mode client, CARLA N; host = CARLA PC)
scripts/run_rtsp_stream.sh host:=192.168.13.45

# Case B — 원격 PC (Mode server, CARLA N): MediaMTX 로컬 + mux listen
ros2 launch kiapi_carla_bridge kiapi_carla_rtsp_stream.launch.xml \
  mux_mode:=listen rtsp_host:=127.0.0.1

# Case B — CARLA PC (Mode client, CARLA Y): bridge dial
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml \
  network:=wired_rtsp_broadcast \
  mux_mode:=connect mux_host:=121.185.x.x rtsp_url_host:=121.185.x.x
```

**subscribe (teleoperation / autoware)**

```bash
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml \
  transform_mode:=subscribe subscribe_source:=teleop vehicle_id:=2
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml \
  transform_mode:=subscribe subscribe_source:=autoware
```

키보드 teleop·트래킹 카메라는 [스폰 포즈 GUI와 보조 노드](docs/spawn_pose_gui.md)를 보세요.

### 5.b. scripts for docker compose

전제: 패키지 루트에서 실행. `scripts/docker_*` = Docker 이미지, `scripts/run_*` = 로컬 colcon.

**publish (bridge)**

```bash
scripts/docker_run_compose.sh build
scripts/docker_run_compose.sh                              # 기본 bridge launch
scripts/docker_run_compose.sh launch network:=wired vehicle:=mkz
scripts/docker_run_compose.sh gui
scripts/docker_run_compose.sh net-check
scripts/docker_run_compose.sh bash
```

**publish (rtsp)**

```bash
# Case C — CARLA PC (Mode server)
scripts/docker_rtsp_broadcast.sh                           # MediaMTX만 (브리지는 자동 기동 안 함)
scripts/docker_run_compose.sh launch network:=wired_rtsp_broadcast gui:=true
scripts/docker_run_compose.sh launch network:=wired_rtsp_broadcast
scripts/docker_rtsp_broadcast.sh down

# Case C — 다른 PC (Mode client; host = CARLA PC)
scripts/docker_run_compose.sh run ros2 launch kiapi_carla_bridge \
  kiapi_carla_rtsp_stream.launch.xml host:=192.168.13.45

# Case B — 원격 PC (Mode server): MediaMTX + stream listen
scripts/docker_rtsp_broadcast.sh
scripts/docker_run_compose.sh run ros2 launch kiapi_carla_bridge \
  kiapi_carla_rtsp_stream.launch.xml mux_mode:=listen rtsp_host:=127.0.0.1
```

**subscribe (teleoperation / autoware)**

```bash
scripts/docker_run_compose.sh launch \
  transform_mode:=subscribe subscribe_source:=teleop vehicle_id:=2
scripts/docker_run_compose.sh launch \
  transform_mode:=subscribe subscribe_source:=autoware
```

## 6. Related documents

| 문서 | 내용 |
|---|---|
| [config 설정](docs/config.md) | config 위치·이름, launch에서 고르기, 파라미터, 센서, RTSP/mux |
| [로컬라이제이션 모드](docs/localization_modes.md) | `mode.publish.select` 6모드, `evaluate`의 truth/gnss TF, `transform none`, 좌표 변환 |
| [네트워크 점검](docs/network_check.md) | `carla_net_check`, 대역폭 가이드 |
| [게스트 모드](docs/guest_mode.md) | 다른 브리지가 tick하는 서버에 내 차량 추가 (0.10.0) |
| [teleop 표시](docs/teleop_display.md) | `/server/display_out` → CARLA 표시 (센서 없음) |
| [Autoware 표시](docs/autoware_display.md) | Autoware ego/tracking/trajectory 디지털 트윈 |
| [스폰 포즈 GUI](docs/spawn_pose_gui.md) | HD 맵 GUI, 실행·트래픽·날씨 탭, 키보드 teleop, 트래킹 카메라 |
| [CARLA 0.10.0 / 1.0](docs/carla_010.md) | 클라이언트 교체, 0.9와의 차이, Autoware 연동, 측정 도구 |
| [accel/brake map 설정](docs/accel_brake_map.md) | `carla_accel_map_010` 측정 → Autoware 반영 |

외부:

- [CARLA UE5 quickstart](https://carla-ue5.readthedocs.io/en/latest/start_quickstart/)
- [ros-carla-msgs / ros-bridge](https://github.com/carla-simulator/ros-bridge)
