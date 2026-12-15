# Autoware 표시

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
- **카메라**(`camera_mode`): `ego`는 ego를 [트래킹 카메라](spawn_pose_gui.md#트래킹-카메라)와 같은 chase/top 시점으로 따라가고,
  `none`은 spectator를 움직이지 않습니다. 트래킹 카메라나 teleop 표시 카메라와 동시에 쓰지 마세요.

[스폰 포즈 GUI](spawn_pose_gui.md)의 `실행` 탭 `Autoware 표시` 카드로도 띄울 수 있습니다.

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
