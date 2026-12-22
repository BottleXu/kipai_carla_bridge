# CARLA 0.10.0 / 1.0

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
- 차량 속도: `/carla/ego_vehicle/velocity`에 `geometry_msgs/TwistStamped`를 발행합니다.
  `header.frame_id`는 `base_link`이고, `twist.linear`와 `twist.angular`는 차체 좌표계 속도입니다.
  `twist.linear.x`는 전진 방향 속도이며 후진하면 음수입니다. YABLOC의 `input_vehicle_velocity`에
  연결할 수 있습니다. `mode.transform: subscribe`처럼 odometry를 발행하지 않는 경우에도 발행합니다.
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
[accel/brake map 설정](accel_brake_map.md)을 보세요.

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
파일과 비교합니다. ioniq5 결과와 사용법은 [config 문서](config.md#ioniq5-lidar-보정-rosbag)에 있습니다.

```bash
ros2 run kiapi_carla_bridge carla_lidar_calibrate_010 bag reference/ioniq5/rosbag/case_* \
  --config config/010/ioniq5/wired.yaml --write --output config/010/ioniq5/ioniq5_lidar_calibration.yaml
ros2 run kiapi_carla_bridge carla_lidar_calibrate_010 live /carla/ego_vehicle/lidar \
  --reference config/010/ioniq5/ioniq5_lidar_calibration.yaml --density
```
