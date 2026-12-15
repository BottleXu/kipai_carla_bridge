# teleop 표시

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
| `camera_view`, `chase_*`, `top_*`, `view_yaw_offset` | config | `camera_mode vehicle`의 시점 ([트래킹 카메라](spawn_pose_gui.md#트래킹-카메라)와 같은 의미) |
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
