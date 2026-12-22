# 스폰 포즈 GUI와 보조 노드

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
`view_yaw_offset`에 있고, 같은 파일의 `camera_view`와 시점 값은 [teleop 표시](teleop_display.md) 노드가 씁니다.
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

## 스폰 포즈 GUI

`carla_gui`는 `maps/`의 HD 맵 SHP(기본은 KIAPI 주행시험장)를 CARLA 좌표로 그리고,
그 위에서 ego 차량 위치를 고르는 독립 GUI(PyQt5, teleoperation DPU 런처/모니터와 같은 다크 테마)입니다.
ROS 노드가 아니며 CARLA 0.10.0 클라이언트만 씁니다. 화면 오른쪽이 CARLA x(동쪽), 위쪽이 북쪽(-CARLA y)
입니다. `python3-pyqt5`, `python3-psutil`, `geopandas`가 필요합니다.

```bash
ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml gui:=true   # 브리지와 함께
ros2 run kiapi_carla_bridge carla_gui                  # 시작할 때 서버에 연결
ros2 run kiapi_carla_bridge carla_gui --config config/010/ioniq5/default.yaml  # config의 host 등 사용
ros2 run kiapi_carla_bridge carla_gui --offline        # SHP만 (나중에 Connection 탭 "연결")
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

탭 순서: **Connection** (첫 탭) → 스폰 포즈 → 실행 → 시간·날씨 → 트래픽.

- **Connection** (시나리오 Case A/B/C — README §3):
  - Bridge role `CARLA client control`(기본, Case A): 이 PC가 CARLA 서버에 **2000/2001**로 붙고 bridge(DDS).
    Mode / dial IP / CARLA running 숨김(항상 Y). CARLA host/port → Connect.
  - Bridge role `Remote Connection`(Case B/C, **85xx**): Mode·CARLA running 표시. param은
    `wired_rtsp_broadcast` 권장.
    - **Mode `server`**: 이 PC가 listen (MediaMTX 로컬). CARLA Y → bridge listen; CARLA N → RTSP stream listen.
    - **Mode `client`**: dial 대상 IP. CARLA N → **CARLA client IP** + RTSP stream dial;
      CARLA Y → **Server host IP** + bridge dial.
    - Case B(NAT): 원격=server+N, CARLA PC=client+Y+Server host=공인 IP.
    - Case C(LAN 85xx): CARLA=server+Y, 다른 PC=client+N+**CARLA client IP**.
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
| 게스트 브리지 | `kiapi_carla_bridge.launch.xml operation_mode:=guest` | **mode** `publish`/`subscribe`/`none` → **publish:** vehicle+config+TF → **subscribe:** source(`autoware`/`teleop`)+ID. 기본 vehicle `mkz`, config `wifi_guest`. **CARLA role_name** 입력란(기본 `guest_vehicle`)의 값을 `role_name:=`으로 전달. 비어 있거나 스폰 포즈 탭의 `role_name`과 같으면 실행하지 않음. ROS 토픽과 TF 프레임은 `/carla/ego_vehicle` |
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

**`트래픽` 탭**의 **ego 차량 autopilot**은 브리지 config의 `autopilot`과 별개인 기능입니다. `ego autopilot`을
켜면 서버의 ego 차량(`role_name`)을 Traffic Manager autopilot으로 주행시키고, 끄면 autopilot을 해제합니다.
실행 중인 브리지에는 `ros2 param set /carla_simple_bridge autopilot`으로 같은 값을 전달합니다. autopilot이
켜져 있는 동안 브리지는 `vehicle_control_cmd`를 적용하지 않고, 끄면 다시 적용합니다. GUI에서 브리지를 시작할
때는 이 토글 상태가 `autopilot:=true` 또는 `autopilot:=false`로 전달됩니다. 브리지 mode가 `subscribe`이면
ego 차량 물리가 꺼져 있어 토글을 사용할 수 없습니다.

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
