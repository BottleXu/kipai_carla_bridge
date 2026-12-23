# config 파일 설정

브리지(`carla_simple_bridge_node*`)와 트래킹 카메라는 ROS 2 파라미터 YAML 파일 하나로 설정합니다.
이 문서는 config 파일의 위치, launch가 파일을 고르는 방식, 모든 파라미터와 센서 설정 방법을 설명합니다.

- [파일 위치와 이름](#파일-위치와-이름)
- [launch에서 config 고르기](#launch에서-config-고르기)
- [새 config 만들기](#새-config-만들기)
- [파라미터](#파라미터)
- [센서](#센서)
- [CARLA 버전별 차이](#carla-버전별-차이)
- [예시](#예시)

## 파일 위치와 이름

**010**은 차량 폴더 아래 param yaml입니다. **916**은 예전처럼 `<network>_<vehicle>.yaml`입니다.

```
config/
  010/   CARLA 0.10.0 (version:=010) — <vehicle>/<param>.yaml
    ioniq5/
      default.yaml     기본 (센서 없음). host 192.168.13.45, KIAPI
      wifi.yaml        저대역폭 센서 (실차 ioniq5 장착)
      wired.yaml       고대역폭 센서 + Alpamayo2-Edge 6카메라
      wired_rtsp_broadcast.yaml  wired 센서 + RTSP/mux broadcast (CARLA PC; mux small+lidar 포트)
      wireless_rtsp_stream.yaml  원격 PC stream 노드 carla_rtsp_stream_010용 (브리지 config 아님)
    mkz/
      default.yaml     센서 없음
      wifi.yaml / wired.yaml / wifi_guest.yaml
    mustang/default.yaml  등 서버 blueprint별 기본 (센서 없음)
    ioniq5_light/, ioniq5_lidar/, avante/, ioniq_q/, ...
  916/   CARLA 0.9.16 (version:=916)
    wifi_model3.yaml   기본값. Town07, vehicle.tesla.model3, 저대역폭 센서
    wired_model3.yaml  Town01, vehicle.tesla.model3, 고대역폭 센서
  osm/kiapi_260107/    lanelet2 맵과 map_projector_info.yaml (로컬라이제이션 모드용)
```

- `vehicle`은 `config/010/<vehicle>/` 폴더 이름입니다 (`ioniq5`, `mkz`, `mustang`, …).
- `network`(param): `default`(센서 없음, **010 기본**), `wifi`(저대역폭 센서), `wired`(고대역폭),
  `wired_rtsp_broadcast`(RTSP broadcast, [카메라와 센서 전송](#카메라와-센서-전송-rtsp-mux)).
  게스트는 `operation_mode:=guest`일 때 `<network>_guest.yaml` (예: `mkz/wifi_guest.yaml`,
  `network:=wifi vehicle:=mkz`). 대역폭은 [네트워크 점검](network_check.md)으로 확인합니다.

YAML의 최상위 키는 `/**`라서 이 파일을 읽는 모든 노드(브리지, 트래킹 카메라)에 같은 값이 들어갑니다.

```yaml
/**:
  ros__parameters:
    host: "192.168.13.7"
    ...
```

## launch에서 config 고르기

`kiapi_carla_bridge.launch.xml`은 다음 경로의 파일을 읽습니다.

```
010: .../config/010/<vehicle>/<network>[_guest].yaml
916: .../config/916/<network>_<vehicle>.yaml
```

| 인자 | 기본값 | 설명 |
|---|---|---|
| `version` | `010` | 디렉터리와 실행 파일(`_010` 접미사)을 고릅니다 |
| `network` | `default` (010) / `wifi` (916) | param stem (`default`, `wifi`, `wired`, …) |
| `vehicle` | `ioniq5` (010) / `model3` (916) | 차량 폴더(010) 또는 이름(916) |
| `operation_mode` | `""` (config) | `guest`이면 `<network>_guest.yaml` (`vehicle:=mkz network:=wifi`). [게스트 모드](guest_mode.md) |
| `params_file` | 위 경로 | 파일 전체 경로. 주면 위 인자로 정한 경로 대신 이 파일을 씁니다 |

```bash
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml                                # 010/ioniq5/default.yaml
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml network:=wifi                  # 010/ioniq5/wifi.yaml
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml network:=wired                 # 010/ioniq5/wired.yaml
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml vehicle:=mkz                   # 010/mkz/default.yaml
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml vehicle:=mkz network:=wired    # 010/mkz/wired.yaml
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml operation_mode:=guest vehicle:=mkz network:=wifi  # mkz/wifi_guest
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml version:=916 vehicle:=model3 network:=wired    # 916/wired_model3
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml params_file:=$HOME/my_bridge.yaml
```

`kiapi_carla_tracking_camera.launch.xml`도 `version`, `network`, `vehicle`로 고릅니다. 트래킹 카메라는
config에서 `host`, `port`, `role_name`만 씁니다.
`operation_mode:=guest`이면 `mode.operation guest`, `num_vehicles: 0`, `num_walkers: 0`을 config와 launch
인자에 상관없이 덮어씁니다([게스트 모드](guest_mode.md)).

### launch 인자로 덮어쓰기

launch 인자 `host`, `port`, `town`, `role_name`, `spawn_point_index`, `num_vehicles`, `num_walkers`,
`enable_control`과 [mode](#mode) 선택 인자는 주면 config 값을 덮어쓰고, 주지 않으면 config 값을 그대로 씁니다.

| launch 인자 | config 키 |
|---|---|
| `operation_mode` | `mode.operation` |
| `transform_mode` | `mode.transform` |
| `publish_mode` | `mode.publish.select` |
| `truth_source` | `mode.publish.evaluate.truth_source` |
| `subscribe_source` | `mode.subscribe.select` |
| `attach_sensors` | `mode.attach.sensors` |
| `vehicle_id` | `mode.subscribe.teleop.vehicle_id` |

```bash
# config는 ioniq5/default, 서버 주소와 ego pose 방식만 바꿈
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml host:=192.168.11.52 publish_mode:=osm_based_truth
```

XML launch에서는 파라미터를 조건부로 줄 수 없어서, 주지 않은 인자는 노드에 `unset.<이름>`이라는 빈
문자열 파라미터로 남습니다. 노드는 이 파라미터를 쓰지 않으므로 동작에는 영향이 없습니다.

그 밖의 파라미터(`vehicle_filter`, 센서, `mode.subscribe.autoware.*` 등)는 launch 인자가 없으므로 config
파일에서 바꿉니다.

### 주의: config 이름 오타

`version`, `network`, `vehicle`, `operation_mode` 조합에 맞는 파일이 없어도(예: `version:=916 vehicle:=mkz`,
`network:=wired operation_mode:=guest`) launch는 에러 없이 노드를 띄우고, 노드는 코드 기본값으로 동작합니다.
로그에 `connecting to CARLA at localhost:2000`이 나오면 조합에 맞는 파일이 있는지부터 확인하세요.

```bash
ls $(ros2 pkg prefix kiapi_carla_bridge)/share/kiapi_carla_bridge/config/010/*/
```

## 새 config 만들기

1. 차량 폴더를 만들고 `default.yaml`(센서 없음)을 두거나, 가까운 폴더를 복사합니다.

   ```bash
   cd ~/3rdparty/carla/carla_ws/src/kiapi_carla_bridge/config/010
   cp -r mustang mycar
   # 또는 센서 키트: cp ioniq5/wifi.yaml mycar/wifi.yaml
   ```

2. `vehicle_filter`, 주석의 `Select with:` 줄과 필요한 값을 고칩니다.
3. 다시 빌드합니다. `--symlink-install`이어도 새 파일/폴더는 빌드해야 install에 링크가 생깁니다.
   기존 파일 수정은 빌드 없이 바로 반영됩니다.

   ```bash
   cd ~/3rdparty/carla/carla_ws
   colcon build --symlink-install --packages-select kiapi_carla_bridge
   ```

4. `vehicle:=mycar`로 실행합니다(`network` 기본값이 `default`이므로 `010/mycar/default.yaml`).

설치하지 않고 써 보려면 `params_file:=<전체 경로>`를 줍니다.

## 파라미터

기본값은 config에 값이 없을 때 노드가 쓰는 코드 기본값입니다. 시간 단위는 따로 적지 않으면 초입니다.

### 서버 접속

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `host` | `localhost` | CARLA 서버 IP |
| `port` | `2000` | RPC 포트. 센서 스트리밍은 `port + 1`을 씁니다 |
| `timeout` | `10.0` | CARLA 클라이언트 타임아웃 (벽시계) |

### 시뮬레이션

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `town` | `""` | 로드할 맵. `""`나 `none`이면 현재 맵 유지. `mode.operation own`에서만 적용 |
| `fixed_delta_seconds` | `0.05` | tick 간격 (시뮬레이션 시간). 브리지가 tick을 진행할 때만 적용 |
| `real_time_factor` | `0.0` | 시뮬레이션 속도 상한 (시뮬레이션 시간 / 벽시계). `1.0`이면 실시간, `0` 이하면 제한 없음. 브리지가 tick을 진행할 때만 적용. 0.10.0 전용 |
| `tick_timeout` | `10.0` | `world.tick()` / `wait_for_tick()` 대기 한도 (벽시계) |
| `sensor_timeout` | `1.0` | 센서가 현재 프레임 데이터를 보낼 때까지 기다리는 한도 (벽시계) |

동기 모드에서는 매 tick마다 모든 센서 데이터를 기다립니다. 네트워크가 느리면 `sensor_timeout`을
늘리기보다 센서 데이터를 줄이는 편이 낫습니다([네트워크 점검](network_check.md)).

동기 모드의 tick은 서버와 네트워크가 허용하는 만큼 빨리 돌기 때문에, 제한이 없으면 시뮬레이션 시간이
실제보다 1.5–2배 빨리 흐를 수 있습니다. 그러면 Autoware가 실차보다 많은 데이터를 처리해야 하고,
벽시계 기준 timeout과 시뮬레이션 시간이 어긋납니다. 0.10.0 host config는 `real_time_factor: 1.0`으로
실시간에 맞춥니다. 이 값은 상한일 뿐이라 서버가 느리면 1배보다 느려질 수 있습니다. 1초 넘게 뒤처지면
따라잡으려고 몰아서 tick하지 않고 기준점을 다시 잡습니다.

### ego 차량

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `role_name` | `ego_vehicle` | 차량 `role_name`. 토픽 접두어 `/carla/<role_name>`과 TF 프레임 이름으로도 쓰임 |
| `vehicle_filter` | `vehicle.lincoln.mkz` (916: `vehicle.tesla.model3`) | blueprint 필터. 여러 개가 맞으면 무작위로 하나 |
| `spawn_point` | `""` | `"x,y,z,roll,pitch,yaw"` (CARLA 좌표, m, deg). 비어 있으면 `spawn_point_index` 사용 |
| `spawn_point_index` | `0` | 맵 스폰 포인트 번호. 막혀 있으면 다음 번호를 차례로 시도 |
| `ego_collisions` | `true` | `false`면 ego 차량 충돌을 끔(0.10.0만). 다른 액터와 LiDAR ray가 차체를 통과하고, 바퀴는 그대로 도로 위를 달림. attach한 차량은 브리지 종료 때 다시 켬 |

`spawn_point`는 쉼표로 구분한 **문자열**입니다(센서의 `spawn_point`는 리스트). CARLA 좌표는 왼손 좌표계라
y축이 오른쪽입니다.

```yaml
spawn_point: "319.3, -1240.8, 8.4, 0, 0, 170.9"
```

스폰 포인트 목록은 Python으로 확인할 수 있습니다.

```bash
python3 -c "import carla; c = carla.Client('192.168.13.7', 2000); c.set_timeout(10)
for i, p in enumerate(c.get_world().get_map().get_spawn_points()): print(i, p.location, p.rotation.yaw)"
```

### 제어

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `enable_control` | `true` | `/carla/<role>/vehicle_control_cmd`를 구독해 차량에 적용 (`mode.transform subscribe`에서는 끔) |
| `cmd_timeout` | `0.5` | 이 시간(시뮬레이션 시간) 동안 명령이 없으면 브레이크 |
| `wait_for_command` | `false` | 매 tick 후 새 명령이 올 때까지 다음 tick을 멈춤 (제어기와 lock-step) |
| `autopilot` | `false` | `true`면 ego 차량을 Traffic Manager(`tm_port`) autopilot에 등록해 CARLA autopilot으로 주행. 이때 `vehicle_control_cmd`는 적용하지 않음. `mode.transform subscribe`에서는 차량 물리가 꺼져 있어 사용하지 않음. attach한 차량은 브리지 종료 때 autopilot을 끔. launch 인자 `autopilot:=true`로 덮어쓸 수 있음. GUI 트래픽 탭의 `ego autopilot`은 이 값과 별개로 ego 차량의 autopilot을 켜고 끔. 실행 중에는 `ros2 param set /carla_simple_bridge autopilot true` 또는 `false`로 바꿀 수 있음 |

### mode

동작 모드와 ego pose 방식은 `mode` 묶음 하나에 있습니다. 모든 선택지의 설정을 저장해 두고 선택 키 4개로
하나씩 고릅니다. 선택되지 않은 블록은 읽지도 검증하지도 않으므로 값을 지우지 않고 남겨 둡니다. 선택 키나
고른 블록의 필수 값이 잘못되면 노드는 `ValueError`로 시작하지 않습니다.

```yaml
    mode:
      operation: "own"          # own | attach | passive_attach | guest
      transform: "publish"      # publish | subscribe (010) | none
      attach:                   # operation attach, passive_attach
        sensors: "spawn"
        timeout: 30.0
      publish:                  # transform publish
        select: "direct"
        map_projector_info: "osm/kiapi_260107/map_projector_info.yaml"
      subscribe:                # transform subscribe (010)
        select: "autoware"      # autoware | teleop
        stale_timeout: 1.0
        z_offset: 0.0
        autoware: {topic: "/localization/kinematic_state", map_frame: "osm",
                   map_projector_info: "osm/kiapi_260107/map_projector_info.yaml",
                   grid_convergence: true, offset_x: 1.484}
        teleop: {topic: "/server/display_out", vehicle_id: 1, offset_x: 0.0,
                 heading_offset_deg: 0.0, utm_origin: ""}
```

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `mode.operation` | `own` | tick과 차량 담당. `own`: 스폰하고 tick, `attach`: `role_name`이 같은 기존 차량에 연결하고 tick, `passive_attach`: 다른 클라이언트의 tick과 차량을 따라감, `guest`: 다른 브리지의 tick을 따라가며 자기 차량 스폰([게스트 모드](guest_mode.md)) |
| `mode.transform` | `publish` | `publish`: CARLA pose를 odometry와 TF로 발행, `subscribe`: 외부 pose로 차량을 옮김(0.10.0), `none`: odometry만 발행하고 ego pose TF 없음 |
| `mode.attach.sensors` | `spawn` | `attach`, `passive_attach`: `spawn`은 config의 센서를 붙이고, `existing`은 차량에 이미 붙은 센서를 씀 |
| `mode.attach.timeout` | `30.0` | `attach`, `passive_attach`에서 차량을 기다리는 시간 (벽시계) |
| `mode.publish.select` | `direct` | `direct`, `evaluate`, `gnss`, `osm_based_gnss`, `truth_utm`, `osm_based_truth` |
| `mode.publish.evaluate.truth_source` | `direct` | `evaluate`만: `direct`, `gnss`, `osm_based_gnss`, `truth_utm`, `osm_based_truth`. `map` 좌표계와 truth pose를 그 방식으로 계산. 브리지는 `map` → `truth`, `map` → `gnss`를 발행하고 `map` → `<role>`은 로컬라이제이션이 발행 |
| `mode.publish.map_projector_info` | `""` | `osm_based_*`와 `evaluate.truth_source` `osm_based_gnss`/`osm_based_truth`에 필수. 상대 경로는 `share/kiapi_carla_bridge/config` 기준 |
| `mode.subscribe.select` | `autoware` | `autoware`, `teleop` |
| `mode.subscribe.stale_timeout` | `1.0` | 이보다 오래된 pose는 적용하지 않고 마지막 위치 유지 (벽시계) |
| `mode.subscribe.z_offset` | `0.0` | 노면 위 높이 (m) |
| `mode.subscribe.autoware.topic` | `/localization/kinematic_state` | `nav_msgs/Odometry` (`base_link`, `header.frame_id` `map`) |
| `mode.subscribe.autoware.map_frame` | `osm` | Autoware `map` 좌표: `osm`(`map_projector_info` 로컬), `utm`(UTM52N), `carla`(`direct`와 같은 CARLA 좌표) |
| `mode.subscribe.autoware.map_projector_info` | `""` | `map_frame osm`의 `map_projector_info.yaml`(필수) |
| `mode.subscribe.autoware.grid_convergence` | `true` | 브리지가 `osm`/`utm` pose에 넣는 UTM 자오선 수렴각을 되돌림 |
| `mode.subscribe.autoware.offset_x` | `0.0` | `base_link`(뒤 차축) -> actor 원점, 앞쪽 (m). ioniq5 config는 `1.484` |
| `mode.subscribe.teleop.topic` | `/server/display_out` | `display_info_msgs/DisplayInfoTransmit` |
| `mode.subscribe.teleop.vehicle_id` | `1` | 따라갈 차량 |
| `mode.subscribe.teleop.offset_x` | `0.0` | 서버 위치 -> actor 원점, 앞쪽 (m) |
| `mode.subscribe.teleop.heading_offset_deg` | `0.0` | heading 보정 (deg) |
| `mode.subscribe.teleop.utm_origin` | `""` | CARLA 원점의 UTM52N `"easting, northing"`. `""`이면 OpenDRIVE 헤더 |

`publish` 방식별 차이와 선택 방법은 [로컬라이제이션 모드](localization_modes.md), `subscribe` 동작은
[README Running modes](../README.md#3-running-modes)와 [로컬라이제이션 모드](localization_modes.md)를 보세요.

### NPC 트래픽

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `num_vehicles` | `0` | NPC 차량 수 (Traffic Manager autopilot) |
| `num_walkers` | `0` | NPC 보행자 수 |
| `tm_port` | `8000` | Traffic Manager 포트 |
| `seed` | `-1` | NPC 스폰 위치·blueprint 선택과 Traffic Manager의 난수 seed. 0 미만이면 매번 무작위 |

### 카메라와 센서 전송 (RTSP, mux)

0.10.0 / 1.0 브리지만 지원합니다. 기본값은 모두 꺼져 있어 DDS로만 발행합니다. 켜면 브리지가 CARLA PC에서만
시작합니다(`host`가 loopback이나 이 PC의 주소가 아니면 `ValueError`). 사용법은
[README 네트워크 연결](../README.md#3-network-connection), 대역폭은 [네트워크 점검](network_check.md)을 보세요.

호스트 사이에는 DDS를 쓰지 않습니다. 역할별 경로:

| 경로 | 포트(기본) | 내용 |
|---|---|---|
| RTSP (MediaMTX) | `8554` | RGB → H.264 |
| mux **small** | `8555` | `/clock`, `/tf`, `/tf_static`, IMU, GNSS, CameraInfo, odometry, vehicle_status, velocity; **control uplink** |
| mux **lidar** | `8556` | LiDAR만 (`PointCloud2` 또는 압축된 `CompressedPointCloud2`) |

small과 lidar를 나누는 이유: 큰 PointCloud2 `sendall`이 `/clock`·IMU를 막지 않게 하기 위함입니다. stream 클라이언트는
**양쪽 포트에 모두** 연결돼야 브리지가 LiDAR를 보내기 시작합니다(`has_clients`).

```yaml
    publish_image: false
    rtsp: {enable: true, url_host: "127.0.0.1", port: 8554, path_prefix: "carla", bitrate_kbps: 4000, key_int: 10}
    mux:
      enable: true
      mode: listen          # listen | connect
      host: ""              # remote PC when mode=connect
      bind: "0.0.0.0"
      port: 8555
      lidar_port: 8556
      lidar_transport: zstd   # raw | zstd | draco
      publish_local_dds: false
```

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `publish_image` | `true` | `rtsp.enable`일 때 RGB 카메라의 `sensor_msgs/Image`도 이 PC의 DDS에 발행. depth, semantic 카메라는 항상 발행 |
| `rtsp.enable` | `false` | RGB 카메라를 H.264 RTSP로 송출 (`rtsp://<url_host>:<port>/<path_prefix>/<카메라 이름>`) |
| `rtsp.url_host` | `127.0.0.1` | 브리지가 publish할 RTSP 서버(MediaMTX) 주소 |
| `rtsp.port` | `8554` | RTSP 서버 포트 |
| `rtsp.path_prefix` | `carla` | RTSP path 접두어 |
| `rtsp.bitrate_kbps` | `4000` | 카메라당 H.264 비트레이트 (kbit/s) |
| `rtsp.key_int` | `10` | IDR 프레임 간격(프레임). 수신 쪽은 연결 후 최대 이만큼 기다림 |
| `mux.enable` | `false` | 카메라 외 토픽을 TCP sensor mux(small+lidar)로 송출하고 `vehicle_control_cmd`를 small로 받음 |
| `mux.mode` | `listen` | `listen`: 원격이 이 PC로 접속(기본). `connect`: 브리지가 `mux.host`로 접속(사설 IP CARLA → 공인 원격) |
| `mux.host` | `""` | `mux.mode=connect`일 때 원격 PC IP. 보통 `rtsp.url_host`도 같은 주소(원격 MediaMTX) |
| `mux.bind` | `0.0.0.0` | `mux.mode=listen`일 때 bind 주소 |
| `mux.port` | `8555` | **small** 포트 (위 표) |
| `mux.lidar_port` | `8556` | **lidar** 포트 (위 표) |
| `mux.lidar_transport` | `zstd` | LiDAR 압축. **브리지(송신)에서만** 고름. 아래 표 |
| `mux.publish_local_dds` | `false` | mux 토픽을 이 PC의 DDS에도 발행 |

launch 인자 `mux_mode:=`, `mux_host:=`, `rtsp_url_host:=`로 위 값을 덮어쓸 수 있습니다. GUI **Connection** 탭에서
Bridge role `Remote Connection` + Mode `client`(+ CARLA client IP / Server host)가 `mux_mode:=connect` 조합을 넣고,
Mode `server`는 `mux_mode:=listen`을 넣습니다(시나리오 Case B/C — README §3).

#### `mux.lidar_transport`

ROS 2 [`point_cloud_transport`](https://github.com/ros-perception/point_cloud_transport)의 `PointCloudCodec`을 씁니다.
선택은 **broadcast config**(`wired_rtsp_broadcast.yaml`의 `mux.lidar_transport`) 또는 launch/`ros2 param` override입니다.

| 값 | 와이어 타입 | 설명 |
|---|---|---|
| `raw` | `sensor_msgs/msg/PointCloud2` | 압축 없음 |
| `zstd` | `point_cloud_interfaces/msg/CompressedPointCloud2` (`format: zstd`) | 무손실 (기본) |
| `draco` | 같음 (`format: draco`) | 손실, 보통 더 작음 |

`zstd` / `draco` 의존성:

```bash
sudo apt install ros-$ROS_DISTRO-point-cloud-transport-py \
  ros-$ROS_DISTRO-zstd-point-cloud-transport \
  ros-$ROS_DISTRO-draco-point-cloud-transport
# 또는: ros-$ROS_DISTRO-point-cloud-transport-plugins
```

플러그인이 없는데 `zstd`/`draco`를 고르면 브리지 기동 시 오류로 끝납니다. `raw`만 쓸 때는 위 패키지가 없어도 됩니다.

`rtsp.port`, `mux.port`, `mux.lidar_port`는 `port`, `port + 1`, `port + 2`, `tm_port`, **서로**와 달라야 합니다.
RTSP 카메라 fps는 `sensor_tick`(0이면 `fixed_delta_seconds`)에서 정합니다.

mux 프레임은 `uint32 길이 | uint8 버전 | uint8 플래그(bit 0 latched) | uint16 타입 길이 | 타입 |
uint16 토픽 길이 | 토픽 | CDR 페이로드`입니다(big endian). 클라이언트가 느리면 토픽마다 최신 프레임만 남기고
tick은 기다리지 않습니다. small 채널에서는 작은 프레임이 큰 프레임보다 먼저 나갑니다.

#### 원격 stream (`carla_rtsp_stream_010`)

`kiapi_carla_rtsp_stream.launch.xml` + `config/010/<vehicle>/wireless_rtsp_stream.yaml`
(GUI 실행 탭 **RTSP stream** 카드). **코덱은 다시 고르지 않습니다.** lidar 포트로 온
`CompressedPointCloud2`는 `format`으로 decode한 뒤 로컬 DDS에 원래 LiDAR 토픽의 `PointCloud2`로 발행합니다
(Autoware 호환). control은 small 포트로만 올라갑니다.

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `rtsp_host`, `rtsp_port`, `path_prefix` | `127.0.0.1`, `8554`, `carla` | RTSP 서버. Mode client(dial): 상대 MediaMTX. Mode server(`mux_mode=listen`): 보통 `127.0.0.1`(이 PC) |
| `mux_enable` | `true` | sensor mux 구독 |
| `mux_mode` | `connect` | GUI Mode `client`→`connect`(dial). Mode `server`→`listen` |
| `mux_bind` | `0.0.0.0` | `mux_mode=listen`일 때 bind 주소 |
| `mux_host` | `127.0.0.1` | `mux_mode=connect`일 때 Server host(브리지/MediaMTX 쪽) |
| `mux_port` | `8555` | small 포트 (`mux.port`와 같아야 함) |
| `mux_lidar_port` | `8556` | lidar 포트 (`mux.lidar_port`와 같아야 함) |
| `role_name` | `ego_vehicle` | 브리지와 같아야 함. 토픽 `/carla/<role>/<camera>/image/compressed`, frame_id `<role>/<camera>/optical` |
| `cameras` | `["rgb_front"]` | 받을 RTSP 카메라 이름 (브리지 config의 RGB 카메라 이름) |
| `jpeg_quality` | `80` | `CompressedImage` JPEG 품질 |
| `control_topic` | `/carla/<role>/vehicle_control_cmd` | 이 PC에서 구독해 **small** mux로 브리지에 보낼 제어 토픽. `""`이면 끔 |

launch `host:=`는 기본적으로 `rtsp_host`와 `mux_host`를 함께 바꿉니다. `mux_mode:=listen`이면 `mux_host`는
덮지 않습니다(`rtsp_host:=127.0.0.1`을 따로 줄 수 있음).

## 센서

센서는 `sensor_names`와 `sensors.<이름>` 블록으로 정의합니다.

```yaml
    sensor_names: ["rgb_front", "lidar", "imu", "gnss"]
    sensors:
      rgb_front:
        type: "sensor.camera.rgb"
        spawn_point: [2.0, 0.0, 2.0, 0.0, 0.0, 0.0]
        attributes:
          image_size_x: 320
          image_size_y: 240
          fov: 90.0
          sensor_tick: 0.1
```

| 키 | 설명 |
|---|---|
| `sensor_names` | 만들 센서 이름 목록. 없으면 `sensors` 아래 모든 블록을 이름순으로 만듦. **센서를 쓰지 않을 때는 `sensor_names: []`를 쓰지 말고 키와 `sensors` 블록을 모두 생략**한다 (ROS 2가 빈 배열 타입을 못 정해 `parameter is not initialized`가 난다) |
| `sensors.<이름>.type` | CARLA blueprint id. 없으면 경고와 함께 건너뜀 |
| `sensors.<이름>.spawn_point` | 차량 기준 장착 위치 `[x, y, z, roll, pitch, yaw]` (CARLA 좌표: x 앞, y 오른쪽, z 위; m, deg). 생략하면 원점 |
| `sensors.<이름>.attributes` | blueprint 속성. 이름이 틀리면 `unknown attribute` 경고를 남기고 무시 |
| `sensors.<이름>.channel_angles` | LiDAR 채널 고도각 목록(deg, 0.10.0 `sensor.lidar.ray_cast`만). 있으면 `channels`, `upper_fov`, `lower_fov` 대신 씀. [LiDAR 채널 고도각](#lidar-채널-고도각-channel_angles) 참고 |

센서 블록을 지우지 않고 잠시 끄려면 `sensor_names`에서 이름만 빼면 됩니다.

### 지원 타입

| `type` | 발행 토픽 | 메시지 |
|---|---|---|
| `sensor.camera.rgb` | `/carla/<role>/<이름>/image`, `/camera_info` | `Image` (bgra8), `CameraInfo` |
| `sensor.camera.depth` | 같음 | `Image` (32FC1, m), `CameraInfo` |
| `sensor.camera.semantic_segmentation` | 같음 | `Image` (bgra8), `CameraInfo` |
| `sensor.lidar.ray_cast` | `/carla/<role>/<이름>` | `PointCloud2` (mux 시 `mux.lidar_transport`로 압축 가능; 원격 DDS는 항상 `PointCloud2`) |
| `sensor.other.imu` | `/carla/<role>/<이름>` | `Imu` |
| `sensor.other.gnss` | `/carla/<role>/<이름>` | `NavSatFix` |

TF 프레임은 `<role>/<이름>`이고 차량 프레임 `<role>`의 static 자식입니다. 카메라 이미지는
`<role>/<이름>/optical` 프레임(z 앞, x 오른쪽, y 아래)으로 발행됩니다. 모든 데이터는 ROS 규약(오른손
좌표계, y 왼쪽)으로 변환되므로, config의 `spawn_point` y 값과 TF의 y 값은 부호가 반대입니다.

### 주기: `sensor_tick`

`sensor_tick`이 없으면 센서는 매 tick 데이터를 냅니다. 대역폭을 줄이려면 `fixed_delta_seconds`의
정수배로 설정합니다. 예를 들어 `fixed_delta_seconds: 0.05`에서 `sensor_tick: 0.1`이면 10 Hz입니다.
`sensor_tick`이 정수배가 아니면 데이터가 나오는 tick 간격이 고르지 않습니다.

### LiDAR 설정 규칙

한 번의 측정은 `rotation_frequency * fixed_delta_seconds` 바퀴만 스캔합니다. 메시지마다 360도 전체를
받으려면 `sensor_tick`과 관계없이 `rotation_frequency`를 `1 / fixed_delta_seconds`로 둡니다.

| `fixed_delta_seconds` | `rotation_frequency` |
|---|---|
| 0.05 | 20 |
| 0.1 | 10 |

값이 더 작으면 부분 스캔(예: 반 바퀴)이 번갈아 발행됩니다. 스캔 하나의 점 수는
`points_per_second * fixed_delta_seconds`입니다. 0.10.0 ioniq5 Wi-Fi config(1120000 points/s, 0.05초)는
스캔당 56000 ray, `ioniq5/wired`(4390000 points/s)는 219500 ray(방위각 간격 0.21 deg, 실차 VLS-128과 같음)입니다.

### LiDAR 채널 고도각: `channel_angles`

`ray_cast`는 채널을 `upper_fov`와 `lower_fov` 사이에 균등하게 배치하므로, 실차 VLS-128처럼 고르지 않은
고도각 표는 한 액터로 만들 수 없습니다. `channel_angles`를 주면 브리지가 각도를 정렬한 뒤, 같은 간격으로
이어지는 3개 이상의 각도(등차수열에서 0.015 deg 이내)를 다채널 액터 하나로, 나머지를 1채널 액터(ray는
`upper_fov` 각도)로 만듭니다. 모든 액터는 같은 `spawn_point`에 붙고, `points_per_second`는 채널 수 비율로
나눠 가집니다. 같은 frame의 측정이 모두 모이면 한 `PointCloud2`(한 토픽, 한 TF)로 발행합니다.

```yaml
      lidar:
        type: "sensor.lidar.ray_cast"
        spawn_point: [-0.284, 0.0, 2.095, 0.27, -1.05, 0.0]
        channel_angles: [-25.03, -19.59, ..., 11.75, 15.0]   # 128개, float로 씀
        attributes:
          range: 200.0
          points_per_second: 1120000
          rotation_frequency: 20.0
          sensor_tick: 0.1
```

ROS 2 파라미터라서 각도는 모두 소수점이 있는 float로 씁니다(`15`가 아니라 `15.0`). ioniq5 표 128개는
0.11 deg 간격 104채널 액터 하나와 1채널 액터 24개, 모두 25개 액터가 됩니다. `mode.attach.sensors: existing`과
0.9.16 브리지는 `channel_angles`를 쓰지 않습니다.

## CARLA 버전별 차이

| 항목 | 0.10.0 (`010`) | 0.9.16 (`916`) |
|---|---|---|
| 맵 | `Town10HD_Opt`, `Mine_01`, `KIAPI` (직접 추가) | `Town01`, `Town07` 등 서버 패키지의 Town 맵 |
| 기본 차량 | `vehicle.lincoln.mkz` | `vehicle.tesla.model3` |
| 보행자 | 있음 (config 기본값은 `num_walkers: 0`) | 있음 |

- KIAPI 맵은 스폰 포인트가 485개이고, config는 `spawn_point_index: 15`를 씁니다. `Town10HD_Opt`으로
  바꾸면 `spawn_point_index`도 바꾸세요(파일 주석에 `Town10HD_Opt`용 값 2가 있습니다).
- 0.10.0에는 `vehicle.tesla.model3`가 없습니다. 쓸 수 있는 4륜 차량은 `ambulance.ford`,
  `carlacola.actors`, `dodge.charger`, `dodgecop.charger`, `firetruck.actors`, `fuso.mitsubishi`,
  `lincoln.mkz`, `mini.cooper`, `nissan.patrol`, `sprinter.mercedes`, `taxi.ford`(모두 `vehicle.` 접두어)입니다.
- 0.10.0 서버에서 `vehicle.kiapi.ioniq5`는 스폰됩니다(Town10HD_Opt, KIAPI에서 확인).
  `carla_vehicle_info_010` 측정값: CARLA 원점 -> 뒤 차축 x = -1.484 m, 앞바퀴 각도 약 26 deg x steer²
  (steer 1.0에서 27 deg), 길이 4.678 m, 폭 2.171 m(미러 포함).
  `carla_accel_map_010`(KIAPI): 정지 상태에서 throttle 0.42부터 출발, 모든 속도에서 1.8 m/s² 이상은
  throttle 1.0에서만 나옵니다. 브레이크는 0.1당 약 -0.85 m/s²로 선형입니다. 맵 파일은 Autoware의
  `carla_v0_10_0_kiapi_ioniq5_vehicle_launch/config/`에 있습니다.
- `vehicle.kiapi.ioniq5` 메시는 LiDAR 장착 위치(지면에서 약 2.0 - 2.4 m)에 루프 하우징이 있어서, 차량
  충돌이 켜져 있으면 ray가 센서 바로 앞(0.01 - 0.25 m)에서 막힙니다. 원래 위치(2.066 m)에서는 앞쪽
  -20..+20 deg에 먼 점이 하나도 없었고, 보정 위치에서는 ray의 절반 이상이 차체에 맞았습니다. 그래서 ioniq5
  config는 `ego_collisions: false`를 씁니다. 대가로 ego 차량이 다른 차량·물체와 충돌하지 않고 통과합니다.
- 차량이 서 있을 때 `vehicle.kiapi.ioniq5` 원점은 도로면보다 0.022 m(0.021 - 0.023 m,
  `world.ground_projection`) 높습니다. `carla_lidar_calibrate_010 --origin-height`의 기본값입니다.

### ioniq5 센서 장착 위치

`ioniq5/wifi`, `ioniq5/wired`의 센서 `spawn_point`는 실차 ioniq5의 캘리브레이션(KIAPI_ioniq5
`sample_sensor_kit`, `base_link` = 뒤 차축 중심 지면)을 CARLA 차량 원점 기준으로 옮긴 값입니다.

```text
x = x_base_link + R    (R = -1.484 m, CARLA 원점 -> 뒤 차축)
y = -y_base_link
z = z_base_link
yaw = -yaw_base_link   (deg)
```

| 센서 | 실차 링크 (base_link 기준) | `spawn_point` |
|---|---|---|
| `lidar` | `velodyne_top` (1.2, 0, 2.066) | `[-0.284, 0.0, 2.095, 0.27, -1.05, 0.0]` (rosbag 보정, 아래 참고) |
| `rgb_front` | `camera_link` (1.2, 0, 1.5) | `ioniq5/wired`: `[0.416, 0.0, 1.65, …]` (Alpamayo 맞춤 +x/+z); `wifi`는 `[-0.284, 0.0, 1.5, …]` |
| `imu` | `imu_link` (0, 0, 0.8, yaw -89 deg) | `[-1.484, 0.0, 0.8, 0, 0, 89.0]` |
| `gnss` | `gps_link` (0, 0, 0) | `[-1.484, 0.0, 0.0, 0, 0, 0]` |

`ioniq5/wired`는 위 키트에 Alpamayo2-Edge용 6카메라(`rgb_cross_left`/`rgb_front_wide`/`rgb_cross_right`/
`rgb_rear_left`/`rgb_rear_right`/`rgb_front_tele`, 1920×1080, FOV 120/70/30)를 추가합니다. PAI
`sensor_extrinsics.offline`을 FLU→CARLA로 옮긴 뒤 ioniq5 메시 가림을 피하려고 front는 `x+=0.7`,
`z≈1.65`입니다.

Autoware 쪽 `carla_v0_10_0_kiapi_ioniq5_sensor_kit`은 같은 실차 값과 실차 프레임 이름을 씁니다. 장착
위치를 바꾸면 양쪽을 같이 바꾸세요.

### ioniq5 LiDAR 보정 (rosbag)

실차 TF(`velodyne_top` 1.2, 0, 2.066, 기울기 0)는 공칭값이고, 실제 센서는 조금 기울어 있습니다. 실차
rosbag(`reference/ioniq5/rosbag/case_3` - `case_8`)의 `/sensing/lidar/concatenated/pointcloud`를 공칭 TF로
`base_link`에 놓고 지면 평면을 맞추면, 평평한 경로에서 지면이 앞으로 1.05 deg, 왼쪽으로 -0.27 deg 기울어
보입니다(bag 5개, 정속 구간 679 scan, bag 간 차이 0.03 deg 이내). 이 기울기를 센서 자세로 되돌린 값이
CARLA `spawn_point`입니다.

| 항목 | 값 |
|---|---|
| 센서 위치 (base_link) | (1.200, 0, 2.117): 지면에서 센서까지 수직 거리 |
| 센서 자세 (ROS rpy) | roll +0.27, pitch +1.05 (앞이 아래), yaw 0 (지면으로는 알 수 없어 공칭값) |
| CARLA `spawn_point` | `[-0.284, 0.0, 2.095, 0.27, -1.05, 0.0]` (z = 2.117 - 원점 높이 0.022) |
| `channel_angles` | 실차 128채널 고도각 -25.03 .. 15.00 deg (bag 간 차이 0.005 deg 이내) |

`case_7`은 정속 구간이 50 scan보다 적어 빠집니다. 실차 IMU는 이 지면 기울기와 약 2 deg 다르게 나오지만
(IMU 장착 또는 INS 오차로 보임) CARLA IMU 설정은 바꾸지 않았습니다. NDT의 `base_link` pitch(약 1.1 deg)가
LiDAR 기울기를 흡수하므로, Autoware 쪽 sensor kit은 실차와 같은 공칭 TF를 그대로 씁니다.

보정은 `carla_lidar_calibrate_010`으로 다시 만들 수 있습니다.

```bash
# bag 분석 -> 보고서, YAML snippet, 보정 파일; --write면 config의 spawn_point와 channel_angles를 바꿈(주석 유지)
ros2 run kiapi_carla_bridge carla_lidar_calibrate_010 bag reference/ioniq5/rosbag/case_* --sensor lidar \
  --config config/010/ioniq5/wifi.yaml config/010/ioniq5/wired.yaml config/010/ioniq5_lidar/wifi.yaml \
  --write --output config/010/ioniq5/ioniq5_lidar_calibration.yaml

# 브리지(own 또는 attach)가 발행하는 LiDAR를 보정 파일과 비교 (PASS면 0, FAIL이면 2로 종료)
ros2 run kiapi_carla_bridge carla_lidar_calibrate_010 live /carla/ego_vehicle/lidar \
  --reference config/010/ioniq5/ioniq5_lidar_calibration.yaml [--density]
```

`live`는 채널 고도각(0.02 deg), 지면 z0(0.02 m), 앞뒤 기울기(0.1 deg), 방위각 커버리지(빈 5 deg 구간 0),
주기(0.5 Hz)를 비교하고, `--density`면 방위각 간격(0.05 deg)도 비교합니다. 스캔당 점 수와 좌우 기울기는
장면(하늘로 간 ray, 도로 횡경사)에 따라 달라서 참고로만 출력합니다. 192.168.13.40(KIAPI)에서
`ioniq5/wired`, `ioniq5/wifi` 모두 PASS였습니다(z0 -0.070 / -0.067 m, 기준 -0.073 m; 앞 +1.06 / +1.10 deg,
기준 +1.05 deg).

## 예시

### KIAPI 맵에 다른 차량

서버에 있는 blueprint는 `config/010/<vehicle>/default.yaml`(센서 없음)이 이미 있습니다. 예:
`vehicle:=patrol`. 센서를 쓰려면 `ioniq5/wifi.yaml`을 복사해 `patrol/wifi.yaml`로 두고
`vehicle_filter`만 바꿉니다.

```yaml
    vehicle_filter: "vehicle.nissan.patrol"
```

센서 장착 높이(`spawn_point`의 z)는 차량 높이에 맞게 조정합니다.

### 더 느린 연결용으로 센서 줄이기

카메라를 5 Hz로, LiDAR를 32채널로 줄입니다. LiDAR `rotation_frequency`는 그대로 둡니다.

```yaml
      rgb_front:
        type: "sensor.camera.rgb"
        spawn_point: [2.0, 0.0, 2.0, 0.0, 0.0, 0.0]
        attributes:
          image_size_x: 320
          image_size_y: 240
          fov: 90.0
          sensor_tick: 0.2
      lidar:
        type: "sensor.lidar.ray_cast"
        spawn_point: [0.0, 0.0, 2.4, 0.0, 0.0, 0.0]
        attributes:
          range: 75.0
          channels: 32
          points_per_second: 112000
          upper_fov: 2.0
          lower_fov: -24.8
          rotation_frequency: 20.0
          sensor_tick: 0.1
```

바꾼 뒤 `carla_net_check_010 --stream --config <파일>`로 예상 속도를 확인합니다.

### Autoware와 함께 (OSM 맵 좌표)

```yaml
    mode:
      transform: "publish"
      publish:
        select: "osm_based_truth"
        map_projector_info: "osm/kiapi_260107/map_projector_info.yaml"
```

### 실차 pose로 CARLA 센서 데이터 만들기

Autoware의 `/localization/kinematic_state`로 ego를 옮기고 센서만 발행합니다. 선택 키 하나만 바꿉니다.

```yaml
    mode:
      transform: "subscribe"
      subscribe:
        select: "autoware"
```
