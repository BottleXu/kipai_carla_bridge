# accel/brake map 설정

Autoware로 CARLA 0.10.0 차량을 움직이려면 그 차량에 맞는 `accel_map.csv`와 `brake_map.csv`가 필요합니다.
이 문서는 맵의 의미, `carla_accel_map_010`으로 측정하는 방법, 결과를 Autoware에 반영하는 방법을
설명합니다.

- [배경](#배경)
- [CSV 형식](#csv-형식)
- [준비](#준비)
- [측정 실행](#측정-실행)
- [측정 방법](#측정-방법)
- [출력 읽기](#출력-읽기)
- [Autoware에 반영](#autoware에-반영)
- [팁과 문제 해결](#팁과-문제-해결)

## 배경

Autoware의 `raw_vehicle_cmd_converter`는 제어기가 요청한 가속도를 두 표(페달 x 속도 -> 가속도)로
throttle/brake 페달 값으로 바꿉니다. 브리지는 이 값을 `CarlaEgoVehicleControl`로 받아 차량에 그대로
적용하므로, 맵이 실제 차량 응답과 다르면 Autoware가 원하는 가속을 내지 못합니다.

```mermaid
flowchart LR
  ctrl["Autoware 제어기"] -->|"요청 가속도"| conv["raw_vehicle_cmd_converter"]
  maps["accel_map.csv, brake_map.csv"] --> conv
  conv -->|"actuation_cmd"| vi["carla_vehicle_interface"]
  vi -->|"vehicle_control_cmd"| bridge["kiapi_carla_bridge"]
  bridge -->|"apply_control"| carla["CARLA 0.10.0"]
```

`autoware_carla_interface`에 들어 있는 맵은 CARLA 0.9.x 차량 기준입니다. 0.10.0(Chaos 물리)의 Lincoln
MKZ는 정지 상태에서 throttle 약 0.25 미만이면 출발하지 못합니다. 0.9.x 맵으로는 정지 출발 요청이 throttle
0.14 정도로 바뀌어, Autoware가 출발 명령을 계속 보내도 차가 서 있습니다.

## CSV 형식

두 파일 모두 첫 행은 `default`와 속도 열 [m/s], 이후 각 행은 페달 값과 그 페달·속도에서의 가속도 [m/s²]입니다.

```
default,0,1.39,2.78,4.17,...
0,0.000,-0.120,-0.150,...
0.100,0.010,0.150,0.210,...
0.200,0.020,0.400,0.520,...
```

위 숫자는 형식 예시입니다. 실제 값은 측정 결과를 쓰세요.

- `accel_map.csv`: 행은 throttle, 값은 대부분 양수(가속)입니다.
- `brake_map.csv`: 행은 brake, 값은 음수(감속)입니다.
- 0 행은 두 페달을 모두 뗀 타력 주행이고 두 파일이 같은 값을 공유합니다.
- 컨버터는 각 속도 열에서 가속도로 페달을 역보간합니다. 그래서 각 열은 페달에 대해 **엄격하게 단조**여야
  합니다(accel은 증가, brake는 감소). 측정 도구는 행 사이를 최소 0.01 m/s² 차이가 나게 보정합니다.

## 준비

- 측정 도구 `carla_accel_map_010`은 CARLA 0.10.0 전용입니다. 0.10 Python 클라이언트가 설치돼 있어야
  합니다(`scripts/install_carla_client.sh 1.0 <carla-1.0-*.whl>`).
- 서버에 차량을 스폰할 공간이 있어야 합니다. 도구가 직접 테스트 차량을 스폰하고 끝나면 지웁니다.
- 브리지와 Autoware는 켜 둔 채로 돌려도 됩니다.
  - 월드가 동기 모드면 다른 클라이언트(브리지)의 tick을 따라갑니다. 동기 모드인데 아무도 tick하지
    않으면 `nobody ticks it` 오류로 멈춥니다.
  - 비동기 모드면 서버가 알아서 진행합니다.
- MKZ가 아닌 차량은 차선 추종용 파라미터를 먼저 측정합니다. 이 값은 가속도 계산에는 쓰이지 않지만, 많이
  틀리면 차선을 벗어나 측정이 반복됩니다.

  ```bash
  ros2 run kiapi_carla_bridge carla_vehicle_info_010 --filter vehicle.nissan.patrol
  ```

  출력의 뒤 차축 위치를 `--rear-axle-x`에, steer 1.0일 때 앞바퀴 각도를 `--full-steer-deg`에,
  휠베이스를 `--wheel-base`에 넣습니다. `carla_vehicle_info_010`은 README의
  [차량 파라미터 측정](../README.md#차량-파라미터-측정-carla_vehicle_info_010)을 보세요.

## 측정 실행

```bash
# 기본 격자 (속도 11열 x 페달 0~0.8), sim 시간 약 10분
ros2 run kiapi_carla_bridge carla_accel_map_010 --output-dir ~/mkz_010_maps

# 빠른 확인용 축소 측정
ros2 run kiapi_carla_bridge carla_accel_map_010 --accel-pedals 0.2 0.3 --brake-pedals 0.3 --speeds 0 2.78 5.56

# 다른 차량
ros2 run kiapi_carla_bridge carla_accel_map_010 --filter vehicle.nissan.patrol \
  --wheel-base 3.075 --rear-axle-x -1.6 --full-steer-deg 50 --output-dir ~/patrol_maps
```

마지막 예의 `--wheel-base`, `--rear-axle-x`, `--full-steer-deg` 값은 자리 표시용입니다.
`carla_vehicle_info_010`으로 잰 값을 넣으세요.

### 옵션

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--host`, `--port` | `192.168.13.7`, `2000` | CARLA 서버 |
| `--timeout` | `10.0` | CARLA 클라이언트 타임아웃 [s] |
| `--filter` | `vehicle.lincoln.mkz` | 테스트 차량 blueprint |
| `--spawn-index` | `100` | 처음 시도할 스폰 포인트. 다시 스폰할 때마다 13씩 증가 |
| `--speeds` | `0 1.39 2.78 ... 13.89` | 속도 열 [m/s]. 기본은 Autoware 샘플 맵과 같은 0~50 km/h, 5 km/h 간격 |
| `--accel-pedals` | `0 0.1 ... 0.8` | throttle 행. 0은 항상 추가됨 |
| `--brake-pedals` | `0 0.1 ... 0.8` | brake 행. 0은 항상 추가됨 |
| `--hold` | `2.5` | 스윕에서 지나지 못한 열을 잴 때 페달 유지 시간 [s, sim] |
| `--max-run` | `40.0` | 한 번의 주행 최대 시간 [s, sim] |
| `--retries` | `3` | 충돌·차선 이탈 후 재시도 횟수 |
| `--wheel-base` | `2.850` | pure pursuit용 휠베이스 [m] |
| `--rear-axle-x` | `-1.51` | actor 원점 기준 뒤 차축 x [m] |
| `--full-steer-deg` | `56.0` | steer 1.0일 때 앞바퀴 각도 [deg]. 조향은 steer²에 비례한다고 가정 |
| `--max-lane-offset` | `3.0` | 차선 중심에서 이만큼 벗어나면 그 주행을 중단 [m] |
| `--output-dir` | 없음 | 주면 `accel_map.csv`, `brake_map.csv`를 이 디렉터리에 저장 |

페달과 속도 목록은 공백이나 쉼표로 구분합니다(`--speeds 0 2.78 5.56` 또는 `--speeds 0,2.78,5.56`).

## 측정 방법

도구는 테스트 차량을 하나 스폰하고, 맵 waypoint를 따라가는 pure pursuit로 차선을 유지하면서 페달 행을
하나씩 측정합니다.

| 행 | 주행 | 0 m/s 열 |
|---|---|---|
| 0 (타력) | 최고 속도 열보다 빠르게 만든 뒤 페달을 모두 뗌 | 0 |
| throttle p | 정지 상태에서 p를 유지 (최고 열 도달 또는 속도 포화까지) | 첫 1초 평균 가속도 |
| brake b | 최고 속도 열보다 빠르게 만든 뒤 b로 정지까지 | 0.3~1.0 m/s 구간 기울기 |

- **속도 열 값:** 그 속도를 지나는 시점 ±0.5초의 v(t) 기울기입니다. 속도가 천천히 변하면 열 속도
  ±0.7 m/s(최대 ±3초)까지 넓힙니다. 기울기는 0.25초 간격 차분의 중앙값이라 변속이나 커브의 짧은
  변화에 덜 흔들립니다. 페달을 바꾼 직후 0.5초는 쓰지 않습니다.
- **지나지 못한 열:** 약한 throttle의 포화 속도보다 높은 열처럼 스윕에서 지나지 못한 열은, 그 속도까지
  간 뒤 페달을 `--hold`초 유지해서 잽니다. 출력에 `(held at ...)`로 표시됩니다.
- **강한 brake의 0 m/s 열:** 1 m/s 아래를 너무 빨리 지나가면 가장 낮은 속도 열 값을 복사합니다. brake
  감속은 속도에 거의 무관하기 때문입니다. 출력에 `(0 m/s column copied from ...)`로 표시됩니다.
- **단조 보정:** 마지막으로 열마다 페달에 대해 단조가 되게 보정합니다. 정지 데드존은 0, 0.01, 0.02처럼
  작은 값으로 남으므로, 양의 가속 요청은 출발 가능한 throttle로 보간됩니다.
- **재시도:** 충돌하거나 차선을 벗어나거나 목표 속도에 못 가면, 차량을 지우고 다른 스폰 포인트에서 그
  주행을 다시 합니다(`--retries`회).

실제 걸리는 시간은 서버 속도에 따라 sim 시간보다 깁니다. 중간에 Ctrl+C로 멈추면 테스트 차량을 지우고
끝냅니다.

## 출력 읽기

측정 중에는 행마다 열 값이 출력됩니다.

```
accel 0.30: +0.460 +0.520 ... (held at 13.89)
```

끝나면 요약과 두 CSV를 출력합니다.

```
lowest throttle that starts from standstill: 0.30
throttle 0.10: saturates at 2.10 m/s
throttle 0.40: reaches the highest column
```

- `lowest throttle that starts from standstill`: 정지 상태에서 0.05 m/s² 넘게 가속한 가장 작은 throttle
- `saturates at`: 그 throttle로 더 이상 빨라지지 않는 속도

`vehicle.lincoln.mkz` 측정 결과(Town10HD_Opt, 기본 격자, 약 8분):

- throttle 0.1과 0.2로는 정지 상태에서 출발하지 못합니다. throttle 0.3은 +0.46 m/s²로 출발합니다.
  움직이는 중에는 0.2로도 +0.1~0.3 m/s²입니다.
- throttle 0.4는 최대 약 1.5 m/s²(6~11 m/s 구간)입니다. 12.5 m/s 이상에서는 변속 때문에 가속이 절반
  정도로 줄어듭니다.
- brake 감속은 속도와 거의 무관하고 brake 0.1당 약 -0.67 m/s²입니다(0.8은 약 -5.6 ~ -5.9 m/s²).
- 0.9.x 맵에서 0.143으로 바뀌던 정지 출발 요청(약 0.5 m/s²)은 새 맵에서 throttle 약 0.3이 됩니다.
  다만 보간 때문에 정지 상태에서 약 0.24 m/s² 미만의 요청은 여전히 출발하지 못합니다.

## Autoware에 반영

맵은 Autoware 컨테이너(`autoware_universe`)의 차량 launch 패키지 `config/`에 있습니다. install 쪽 파일이
src를 가리키는 symlink라서 파일만 바꾸고 Autoware를 다시 실행하면 됩니다(다시 빌드할 필요 없음).

```bash
d=/root/autoware/src/launcher/autoware_launch/vehicle/carla_v0_10_0_lincoln_mkz_vehicle_launch/carla_v0_10_0_lincoln_mkz_vehicle_launch/config

# 원본 백업
docker exec autoware_universe bash -c "cp $d/accel_map.csv $d/accel_map.csv.org; cp $d/brake_map.csv $d/brake_map.csv.org"

# 교체
docker cp ~/mkz_010_maps/accel_map.csv autoware_universe:$d/accel_map.csv
docker cp ~/mkz_010_maps/brake_map.csv autoware_universe:$d/brake_map.csv
```

되돌리려면 `.org` 파일을 다시 복사합니다.

### `max_throttle`, `max_brake`

컨버터는 출력 페달을 `max_throttle`, `max_brake`로 자릅니다. MKZ 패키지 설정은 `max_throttle: 0.6`(맵의
모든 속도에서 1.8 m/s² 이상)과 `max_brake: 0.8`입니다. 맵의 페달 범위(`--accel-pedals`,
`--brake-pedals`)를 바꾸면 이 값이 맵의 최대 페달 이하인지, 그 페달로 필요한 가속을 낼 수 있는지 함께
확인합니다.

### 반영 확인

Autoware에서 출발 명령을 낸 뒤, 브리지가 실제로 적용한 페달 값을 봅니다.

```bash
ros2 topic echo /carla/ego_vehicle/vehicle_status --field control
```

정지 출발 때 `throttle`이 출발 가능한 값(MKZ: 약 0.3)까지 올라가고 차가 움직이면 맞게 반영된 것입니다.
`throttle`이 0.1~0.2에 머물고 차가 서 있으면 예전 맵이 쓰이고 있는 것입니다.

`/carla/ego_vehicle/vehicle_control_cmd`의 발행자가 `carla_vehicle_interface` 하나인지도 확인합니다.

```bash
ros2 topic info -v /carla/ego_vehicle/vehicle_control_cmd
```

## 팁과 문제 해결

| 증상 | 해결 |
|---|---|
| `left its lane` / `collision with ...`이 반복됨 | `--spawn-index`를 바꾸거나 `carla_vehicle_info_010`으로 차량 파라미터를 다시 재서 넣음 |
| `could not reach ... m/s within 40 s` | 가속이 느린 차량(트럭 등): `--max-run`을 늘리거나 `--speeds`의 최고 속도를 낮춤 |
| `... failed 4 times: use another --spawn-index` | 그 구역이 측정에 맞지 않음(급커브, 교차로). 다른 `--spawn-index` |
| `the world is in synchronous mode but nobody ticks it` | 브리지를 켜거나, 브리지를 완전히 종료해 월드를 비동기 모드로 되돌림 |
| `carla client ... cannot talk to a UE5 server` | `install_carla_client.sh 1.0 <carla-1.0-*.whl>`로 클라이언트 교체 |
| `no vehicle blueprint matches ...` | `--filter`의 blueprint id 확인 |
| `CARLA error: no free spawn point for ...` | 모든 스폰 포인트가 막힘. 현재 서버에서 `vehicle.kiapi.*`는 위치와 관계없이 이 오류로 실패 |

측정 시간을 줄이려면 먼저 축소 격자로 데드존과 대략의 값을 보고, 필요한 페달 범위만 기본 간격으로
다시 측정합니다.
