# 로컬라이제이션 모드 (`mode.publish.select`)

`mode.transform publish`(기본)에서 브리지는 ego 차량 pose를 `/carla/<role>/odometry`와 TF로 발행합니다.
`evaluate`만 예외입니다. 브리지는 `map` → `truth`와 `map` → `gnss`를 발행하고, `map` → `<role>`은
로컬라이제이션이 발행합니다.
`mode.publish.select`는 이 pose의 **위치를 어디서 구하는지**(CARLA 정답 또는 GNSS 센서)와 **`map`
프레임이 어떤 좌표계인지**(CARLA world, UTM, OSM 맵 로컬)를 정합니다. 설정 방법은
[config 설정](config.md#mode)을 보세요. 외부 pose로 차량을 옮기는 `mode.transform subscribe`는
[README Running modes](../README.md#3-running-modes)에 있습니다.

```yaml
    mode:
      transform: "publish"
      publish:
        select: "osm_based_truth"
        map_projector_info: "osm/kiapi_260107/map_projector_info.yaml"
```

```bash
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml publish_mode:=osm_based_truth
```

- [한눈에 비교](#한눈에-비교)
- [TF 트리](#tf-트리)
- [모드별 설명](#모드별-설명)
- [좌표 변환 상세](#좌표-변환-상세)
- [모드 고르기](#모드-고르기)
- [발행 타이밍](#발행-타이밍)
- [문제 해결](#문제-해결)

## 한눈에 비교

| 모드 | 위치 출처 | `map` 좌표계 | ego TF | odometry `frame_id` | 필요 조건 |
|---|---|---|---|---|---|
| `direct` (기본) | CARLA 정답 | CARLA world (ROS 규약) | `map -> <role>` | `map` | 없음 |
| `evaluate` | `truth_source`와 같은 방식 | `truth_source`의 `map` 좌표계 | `map -> truth`, `map -> gnss`. `map -> <role>`은 로컬라이제이션 | `map` (`child_frame_id` `truth`) | GNSS 센서, pyproj. `osm_based_*`이면 `map_projector_info` |
| `gnss` | GNSS 센서 | UTM52N 절대좌표 | `map -> <role>` | `map` | GNSS 센서, pyproj |
| `osm_based_gnss` | GNSS 센서 | OSM 맵 로컬 | `map -> <role>` | `map` | GNSS 센서, `mode.publish.map_projector_info`, pyproj |
| `truth_utm` | CARLA 정답 | UTM52N 절대좌표 | `map -> <role>` | `map` | pyproj |
| `osm_based_truth` | CARLA 정답 | OSM 맵 로컬 | `map -> <role>` | `map` | `mode.publish.map_projector_info`, pyproj |
| (`mode.transform none`) | CARLA 정답 | CARLA world | 발행 안 함 | `map` | 없음 |

`evaluate`를 제외한 모드에서 자세(orientation)는 CARLA 정답입니다. GEO 계열(`gnss`, `osm_based_gnss`,
`truth_utm`, `osm_based_truth`)은 정답 자세를 UTM 격자 북쪽 기준으로 회전해서 씁니다. twist(속도)는
모든 모드에서 차량 좌표계 기준 정답입니다. `evaluate`의 `map` → `gnss` 자세도 같은 방식으로 돌립니다.

| 모드 | 지연 | GNSS 노이즈 반영 | GNSS 측정 대기 |
|---|---|---|---|
| `direct`, `mode.transform none` | 없음 (현재 프레임) | - | 안 함 |
| `evaluate` | `truth_source`를 따름. `map` → `gnss`는 GNSS | `truth_source`가 `gnss`/`osm_based_gnss`이면 truth에도 반영. `map` → `gnss`에는 반영 | 함 (동기 모드, `gnss` TF) |
| `gnss`, `osm_based_gnss` | 측정이 늦으면 이전 fix 사용 | 반영 | 함 (동기 모드) |
| `truth_utm`, `osm_based_truth` | 없음 (현재 프레임) | 반영 안 함 | 안 함 |

## TF 트리

센서 프레임 `<role>/<센서>`와 카메라 `<role>/<카메라>/optical`은 모든 모드에서 차량 프레임 `<role>`의
static 자식입니다. 모드에 따라 달라지는 것은 차량 프레임 위쪽입니다.

### `direct`, `gnss`, `osm_based_gnss`, `truth_utm`, `osm_based_truth`

TF 구조는 같고 `map`의 좌표계만 다릅니다.

```mermaid
flowchart TD
  mapFrame["map"] -->|"ego pose, 매 tick"| ego["ego_vehicle"]
  ego -->|static| lidar["ego_vehicle/lidar"]
  ego -->|static| cam["ego_vehicle/rgb_front"]
  cam -->|static| optical["ego_vehicle/rgb_front/optical"]
```

### `evaluate`

```mermaid
flowchart TD
  mapFrame["map"] -->|"truth pose, 매 tick"| truth["truth"]
  mapFrame -->|"GNSS pose, 매 tick"| gnss["gnss"]
  mapFrame -->|"로컬라이제이션"| ego["ego_vehicle"]
  ego -->|static| sensors["ego_vehicle/센서들"]
```

브리지는 `map` → `ego_vehicle`을 발행하지 않습니다. 로컬라이제이션이 `map` → `ego_vehicle`을
발행해야 센서 TF가 `map`에 연결됩니다. `truth`와 `gnss`는 차량 원점 pose입니다. GNSS는 장착
위치를 빼서 차량 원점으로 옮깁니다. RViz에서는 추정(`ego_vehicle`), 정답(`truth`), GNSS(`gnss`)를
같은 `map`에서 비교합니다.

### `mode.transform none`

브리지는 ego pose TF를 발행하지 않습니다. 센서 static TF(`ego_vehicle -> ego_vehicle/<센서>`)와 odometry
토픽은 그대로 발행합니다. `map -> ego_vehicle`은 다른 노드가 발행해야 합니다.

## 모드별 설명

### `direct`

CARLA snapshot의 차량 transform을 ROS 규약(오른손 좌표계, y 왼쪽)으로 바꿔 그대로 씁니다. `map`은
CARLA world 원점이고, CARLA 좌표와는 y와 yaw 부호가 반대입니다. 가장 단순하고 지연이 없습니다.

### `evaluate`

로컬라이제이션 평가용입니다. `map` 좌표계와 truth pose는 `mode.publish.evaluate.truth_source`로
고릅니다. 선택지는 `evaluate`를 뺀 publish 방식과 같습니다.

```yaml
    mode:
      publish:
        select: "evaluate"
        evaluate:
          truth_source: "osm_based_truth"   # direct | gnss | osm_based_gnss | truth_utm | osm_based_truth
        map_projector_info: "osm/kiapi_260107/map_projector_info.yaml"
```

| `evaluate.truth_source` | `map` / truth pose | 필요 조건 |
|---|---|---|
| `direct` (기본) | CARLA world (`direct`와 同). GNSS pose는 OpenDRIVE geoReference로 CARLA ROS 좌표에 되돌림 | GNSS 센서 |
| `gnss` | UTM52N. truth pose도 GNSS | GNSS 센서, pyproj |
| `osm_based_gnss` | OSM 맵 로컬. truth pose도 GNSS | GNSS 센서, `map_projector_info`, pyproj |
| `truth_utm` | UTM52N. truth pose는 CARLA 정답 | GNSS 센서, pyproj |
| `osm_based_truth` | OSM 맵 로컬. truth pose는 CARLA 정답 | GNSS 센서, `map_projector_info`, pyproj |

`truth_source`가 `gnss` 또는 `osm_based_gnss`이면 truth도 첫 GNSS fix를 기다립니다. 이때 `truth`와
`gnss` pose는 같습니다. odometry는 truth pose이고 `header.frame_id`는 `map`, `child_frame_id`는
`truth`입니다.

### `gnss`

GNSS 센서(`sensor.other.gnss`)의 위도/경도/고도를 UTM52N(EPSG:32652)으로 바꿔 위치로 씁니다.

- x는 easting, y는 northing, z는 GNSS 고도입니다. 원점은 UTM zone 원점이라 값이 수십만~수백만 m입니다.
- 센서 장착 위치(config의 `spawn_point`, lever arm)만큼 보정하므로 TF는 안테나가 아니라 차량 원점을
  가리킵니다.
- 센서에 설정한 노이즈(`noise_*` 속성)가 위치에 그대로 들어갑니다.
- config에 GNSS 센서가 없으면 시작할 때 오류로 종료합니다. 첫 측정 전까지는 odometry와 TF를 발행하지
  않습니다.

### `osm_based_gnss`

`gnss`와 같지만 `map`이 Autoware lanelet2/OSM 맵의 로컬 좌표계입니다. `map_projector_info`의
`map_origin`을 원점으로 뺀 값이라, Autoware가 같은 `map_projector_info.yaml`로 읽은 lanelet2 맵,
pointcloud 맵과 좌표가 맞습니다.

### `truth_utm`

`gnss`와 같은 UTM52N 좌표계지만 위치를 GNSS 측정 대신 CARLA 정답에서 구합니다. 같은 프레임의 snapshot
위치를 맵 OpenDRIVE 헤더의 `geoReference`로 위도/경도/고도로 바꾼 뒤 UTM으로 변환합니다
([geoReference 처리](#opendrive-georeference-처리)). GNSS 센서가 필요 없습니다.

### `osm_based_truth`

`osm_based_gnss`와 같은 OSM 맵 로컬 좌표계에 `truth_utm`과 같은 정답 위치를 씁니다. GNSS
`NavSatFix`도 같은 OpenDRIVE 헤더로 재계산하므로 KIAPI에서는 두 모드가 맞습니다.

### `mode.transform none`

`mode.publish.select`의 선택지가 아니라 `mode.transform`의 값입니다. pose TF를 다른 노드(예: 로컬라이제이션
스택의 `map -> base_link`와 별도의 `base_link -> ego_vehicle`)가 담당할 때 씁니다.

## 좌표 변환 상세

### UTM과 자오선 수렴각

UTM 격자 북쪽(y축)은 진북과 조금 다릅니다. 차이 각도(grid convergence) γ는 격자 북쪽에서 진북까지의
각도(시계 방향 +)이고 UTM zone 중앙 경선에서 멀어질수록 커집니다. KIAPI(경도 약 128.4°, zone 52 중앙
129°)에서는 약 0.35°입니다. GEO 계열 모드는 CARLA 정답 자세(ENU 기준)를 z축으로 -γ만큼 돌려 UTM 격자
기준 자세로 씁니다. 보정하지 않으면 lanelet2 맵에서 차량 heading이 차선과 γ만큼 어긋납니다.

### LocalCartesianUTM (`osm_based_*`)

`map_projector_info.yaml`은 Autoware 형식이며 `projector_type: LocalCartesianUTM`만 지원합니다(다른
타입이면 시작 시 오류).

```yaml
projector_type: LocalCartesianUTM
vertical_datum: WGS84
map_origin:
  latitude: 35.6470846
  longitude: 128.4019872
  altitude: 47.0
```

- UTM zone은 `map_origin` 경도로 정합니다(KIAPI: 52N).
- x, y = (차량 위치의 UTM 좌표) - (`map_origin`의 UTM 좌표)
- z = (차량 고도) - `map_origin.altitude`
- 상대 경로는 `share/kiapi_carla_bridge/config` 기준이고 `~/...`·절대 경로도 쓸 수 있습니다.
- **기본값:** `osm/kiapi_260107/map_projector_info.yaml`. Autoware `map_path`의 projector와 **같은 map_origin**이어야 합니다.
- **대안:** `osm/kiapi_260107_carla/map_projector_info.yaml` 또는 launch `map_projector_info:=...`.
- 브리지는 projector yaml의 `map_origin`만 쓰고 lanelet2 OSM은 읽지 않습니다(OSM은 Autoware).

### `map_origin.altitude`

Autoware 맵 폴더의 `map_projector_info.yaml`과 **같은 altitude**여야 z가 맞습니다.
`osm/kiapi_260107` 기본 projector는 OpenDRIVE offset z에 맞춘 **40**입니다. 맵을 47 m 내린
실차 projector는 altitude **47**로 맞춥니다.

### OpenDRIVE geoReference 처리

`truth_utm` / `osm_based_truth`의 정답 위치와 `sensor.other.gnss`의 `NavSatFix`는 맵 OpenDRIVE 헤더로
위도/경도/고도를 계산합니다.

- `geoReference` proj 문자열(KIAPI: `+proj=utm +zone=52 +datum=WGS84 +units=m +no_defs`)
- `offset` (KIAPI: x 444800, y 3944600, z 40)
- OpenDRIVE x = CARLA x, OpenDRIVE y = -CARLA y

CARLA Python 클라이언트의 `carla.Map.transform_to_geolocation`은 `+lat_0=... +lon_0=...` 형식만 읽고,
proj 문자열은 읽지 못해 기본 원점으로 계산합니다. 로그의 `WARNING: cannot parse georeference`가 이
경고이며, 브리지는 이 함수 대신 헤더를 직접 쓰므로 무시해도 됩니다.

UE/CARLA 서버 GNSS는 UTM 맵에서 OpenDRIVE `y` 반전을 빼먹는 경우가 있습니다(KIAPI에서 odom과
남북으로 어긋남). 그래서 브리지는 서버가 준 lat/lon을 쓰지 않고, GNSS 센서 transform + OpenDRIVE
헤더로 `NavSatFix`를 다시 계산합니다. 이 경우 CARLA GNSS `noise_*` 속성은 발행 값에 반영되지
않습니다. 헤더에 `+proj=`가 없거나 offset `hdg`가 0이 아니면 경고 후 서버 lat/lon(또는 truth 모드의
`transform_to_geolocation`)으로 넘어갑니다.

## 모드 고르기

| 상황 | 모드 |
|---|---|
| RViz에서 센서 데이터와 차량만 확인 | `direct` |
| 로컬라이제이션(`map -> ego_vehicle`)과 정답·GNSS를 함께 보며 평가 | `evaluate` |
| Autoware + lanelet2 맵, 로컬라이제이션 없이 정답 위치로 planning/control 시험 | `osm_based_truth` |
| Autoware + lanelet2 맵, GNSS 노이즈와 지연까지 포함한 위치 | `osm_based_gnss` |
| 맵 없이 UTM 절대좌표가 필요한 경우 (다른 GIS 데이터와 비교) | `truth_utm` 또는 `gnss` |
| pose TF를 다른 노드가 발행 | `mode.transform none` |
| 실차/Autoware pose로 CARLA 차량을 옮기고 센서 데이터만 받음 | `mode.transform subscribe` (0.10.0) |

`osm_based_*`와 `truth_utm`/`gnss`는 같은 위치를 원점만 다르게 표현합니다. Autoware와 쓸 때는 Autoware가
읽는 `map_projector_info.yaml`과 같은 파일을 지정해야 맵과 맞습니다.

## 발행 타이밍

동기 모드에서 브리지는 tick 직후 같은 프레임의 odometry, TF, 차량 상태를 먼저 발행하고, 그다음에 카메라와
LiDAR 데이터를 발행합니다. 따라서 수신 측이 센서 메시지의 stamp로 TF를 조회할 때 TF가 이미 도착해
있습니다.

GNSS 모드(`gnss`, `osm_based_gnss`)와 `evaluate`는 pose 또는 `map` → `gnss`를 발행하기 전에 그 프레임의
GNSS 측정만 먼저 기다립니다(최대 `sensor_timeout`). 측정이 시간 안에 오지 않으면 이전 fix를 쓰므로,
고속에서는 tick당 `속도 x fixed_delta_seconds`만큼 위치가 뒤처질 수 있습니다(20 m/s, 0.05초면 1 m).
`truth_*` 모드에는 이런 지연이 없습니다. `evaluate`의 truth가 `direct`/`truth_utm`/`osm_based_truth`이면
truth pose에는 이 대기가 필요 없고, `map` → `gnss`만 GNSS 측정을 씁니다.

## 문제 해결

| 로그 | 원인과 해결 |
|---|---|
| `mode.publish.select must be one of ...` | 선택 키 오타. `none`은 `mode.transform`에 씀 |
| `mode.publish 'gnss' needs a sensor.other.gnss sensor` | `sensor_names`에 GNSS 센서를 넣거나 `truth_utm`/`osm_based_truth`를 씀. `evaluate`도 GNSS 센서가 필요함 |
| `mode.publish 'evaluate' needs a sensor.other.gnss sensor` | `sensor_names`에 GNSS 센서를 넣음 |
| `mode.publish gnss: waiting for the first GNSS fix` | GNSS 데이터가 오지 않음. 스트리밍 포트(`port + 1`)와 [네트워크 점검](network_check.md) 확인 |
| `mode.publish.select 'osm_based_truth' needs mode.publish.map_projector_info` | config에 `mode.publish.map_projector_info`를 지정 |
| `mode.publish.evaluate.truth_source 'osm_based_truth' needs mode.publish.map_projector_info` | `osm_based_gnss`/`osm_based_truth` truth_source에도 `map_projector_info`를 지정 |
| `map_projector_info '...' not found` | 경로 확인. 상대 경로는 `share/kiapi_carla_bridge/config` 기준 (예: `osm/kiapi_260107/...`) |
| `projector_type must be 'LocalCartesianUTM'` | MGRS 등 다른 projector는 지원하지 않음 |
| `mode.publish truth_utm: ...; using carla.Map.transform_to_geolocation` | 맵 헤더에 proj 문자열이 없거나 `hdg`가 0이 아님. 결과를 `osm_based_gnss`와 비교 |
| `WARNING: cannot parse georeference` | CARLA 클라이언트 경고. 브리지 동작과 무관 |
| RViz에서 차량이 lanelet2 맵과 수십 m 어긋남 | 브리지와 Autoware의 `map_projector_info.yaml`(특히 `map_origin`)이 같은지 확인 |
| 차량 높이가 PCD 지면과 47 m 어긋남 | `map_origin.altitude`가 쓰는 맵 파일과 맞는지 확인([위 설명](#map_originaltitude-470인-이유)) |
