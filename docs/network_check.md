# 네트워크 점검 (`carla_net_check`)

CARLA 서버가 다른 PC에 있으면 네트워크가 시뮬레이션 속도를 정합니다. 동기 모드에서 브리지는 매 tick마다
모든 센서 데이터를 받은 뒤 다음 tick으로 넘어가기 때문입니다. `carla_net_check`는 연결 상태를 단계별로
점검하고, 센서 처리량을 재서 각 config로 시뮬레이션이 얼마나 빨리 돌지 추정합니다.

- [실행](#실행)
- [점검 단계와 출력 해석](#점검-단계와-출력-해석)
- [config별 속도 추정](#config별-속도-추정)
- [대역폭 가이드](#대역폭-가이드)
- [문제 해결](#문제-해결)

## 실행

| 실행 파일 | 서버 | 추정 대상 config |
|---|---|---|
| `carla_net_check_010` | CARLA 0.10.0 | `config/010/<vehicle>/*.yaml` |
| `carla_net_check` | CARLA 0.9.16 | `config/916/*.yaml` |

설치된 carla Python 클라이언트와 서버 버전이 같아야 RPC와 스트리밍 단계까지 진행합니다.

```bash
# 연결만 점검 (route, ping, TCP, RPC)
ros2 run kiapi_carla_bridge carla_net_check_010

# 센서 처리량 측정과 config별 속도 추정 (브리지를 먼저 끔)
ros2 run kiapi_carla_bridge carla_net_check_010 --stream

# 샘플 수와 카메라 크기를 바꿔 측정
ros2 run kiapi_carla_bridge carla_net_check_010 --host 192.168.13.7 --count 20 --image-size 800x600 --stream

# 직접 만든 config 추정
ros2 run kiapi_carla_bridge carla_net_check_010 --stream --config ~/my_bridge.yaml

# CARLA 0.9.16
ros2 run kiapi_carla_bridge carla_net_check --stream
```

### 옵션

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--host` | `192.168.13.7` | CARLA 서버 IP |
| `--port` | `2000` | RPC 포트. 스트리밍은 `port + 1` |
| `--count` | `10` | ping, TCP 연결, RPC 호출 샘플 수 |
| `--timeout` | `10.0` | CARLA 클라이언트 타임아웃 [s] |
| `--stream` | 끔 | 임시 카메라로 센서 스트리밍 처리량 측정 |
| `--stream-seconds` | `5.0` | 처리량 측정 시간 [s] |
| `--image-size` | `400x300` | 측정용 카메라 크기 `WxH`. 작을수록 샘플이 많음 |
| `--config` | 설치된 config | 속도를 추정할 config 파일 목록 |

도구는 config나 launch 인자를 읽지 않습니다. 서버 주소가 다르면 `--host`로 줍니다.

## 점검 단계와 출력 해석

앞 단계가 실패하면 뒤 단계는 건너뜁니다.

```mermaid
flowchart LR
  route["1 route"] --> ping["2 ping"] --> tcp["3 TCP 2000, 2001"] --> rpc["4 CARLA RPC"] --> stream["5 stream (--stream)"] --> estimate["config별 추정"]
```

### 1. route

서버로 가는 로컬 인터페이스와 유선/무선 여부, 링크 속도를 봅니다.

```
== route
  interface wlo1 (wireless)
  local 192.168.13.72 -> 192.168.13.7 (same subnet)
  note: wireless links usually limit sensor throughput; prefer a wired connection
```

- `wireless`이면 처리량이 수~수십 Mbit/s로 제한되기 쉽습니다. `wifi_*` config를 쓰세요.
- `via gateway ...`가 나오면 라우터를 거칩니다. 같은 서브넷이 더 빠르고 안정적입니다.

### 2. ping

```
== ping (3 packets)
  rtt min 5.374 / avg 5.601 / max 5.807 / mdev 0.177 ms
  packet loss 0%
```

- 유선 LAN은 보통 1 ms 미만, Wi-Fi는 수 ms입니다. `mdev`가 크면(수십 ms) 무선 간섭을 의심합니다.
- packet loss가 있으면 센서 데이터가 재전송으로 늦어집니다.
- `no reply`는 서버 방화벽이 ICMP를 막은 경우일 수 있습니다. 다음 TCP 단계가 열리면 문제없습니다.

### 3. TCP

RPC 포트(`port`)와 센서 스트리밍 포트(`port + 1`)에 실제로 연결해 봅니다.

```
== TCP (10 connects per port)
  port  2000: open, connect min 2.10 / avg 4.80 / max 9.30 / stdev 2.10 ms
  port  2001: open, connect ...
```

- `2000: NOT reachable (Connection refused)`: 서버(`CarlaUnreal.sh`)가 꺼져 있거나 포트가 다릅니다.
`Connection timed out`이면 방화벽이나 라우팅 문제입니다.
- `2001`만 막혀 있으면 RPC는 되지만 **센서 데이터가 오지 않습니다**. 서버 방화벽에서 2001을 엽니다.
- Traffic Manager(`tm_port`, 8000)는 이 도구가 점검하지 않습니다. NPC를 쓸 때만 필요합니다.

### 4. CARLA RPC

```
== CARLA RPC (10 calls)
  first call 25.3 ms
  client 0.10.0 / server 0.10.0
  round trip min 3.10 / avg 5.20 / max 8.70 / stdev 1.40 ms
  map KIAPI, synchronous_mode False, fixed_delta_seconds None
```

- `VERSION MISMATCH`: 클라이언트를 서버 버전으로 바꿉니다(`scripts/install_carla_client.sh`). 0.9.x
클라이언트로 0.10 서버에 접속하면 프로세스가 죽으므로 `carla_net_check_010`은 여기서 멈춥니다.
- `round trip`은 매 tick 제어·조회 호출에 더해지는 지연입니다. tick 간격(`fixed_delta_seconds` 0.05초 =
50 ms)에 비해 작아야 합니다.
- `synchronous_mode True`이면 다른 클라이언트(브리지 등)가 tick을 진행 중입니다.

### 5. 센서 스트리밍 (`--stream`)

임시 RGB 카메라를 매 tick 데이터를 내도록 스폰하고, `--stream-seconds` 동안 받은 이미지 크기를 더합니다.
측정이 끝나면 카메라를 지웁니다.

```
== sensor streaming (400x300 camera, 5s)
  received 96 images, 46.1 MB in 5.0s
  throughput 9.22 MB/s (74 Mbit/s), 19.2 images/s
  per image 52 ms
```

- 월드가 동기 모드면 다른 클라이언트가 tick할 때만 데이터가 흐르므로 경고가 나옵니다. 의미 있는
측정을 하려면 **브리지를 먼저 끄세요**. 브리지가 정상 종료하면 월드가 비동기 모드로 돌아갑니다.
- 비동기 모드에서는 서버 프레임 속도가 이미지 수의 상한입니다. 서버가 느리면 처리량이 실제 네트워크
한계보다 낮게 나올 수 있습니다. `--image-size`를 키우면 네트워크 쪽 한계를 보기 쉽습니다.
- `no images received`: 스트리밍 포트(2001)나 서버 tick을 확인합니다.

## config별 속도 추정

`--stream`으로 처리량을 재면, 각 config가 시뮬레이션 1초당 필요로 하는 데이터량과 비교해 실시간 대비
속도를 추정합니다.

```
== estimated simulation speed per bridge config
  mkz/wifi.yaml        needs   6.66 MB/sim-s -> ~100% of real time (~20.0 ticks/s of 20)
  mkz/wired.yaml       needs  43.53 MB/sim-s -> ~ 21% of real time (~4.2 ticks/s of 20)
```

### 계산식

센서마다 초당 데이터량을 더합니다. `rate`는 `1 / max(sensor_tick, fixed_delta_seconds)`입니다.

| 센서 | 시뮬레이션 1초당 바이트 |
|---|---|
| 카메라 | `image_size_x x image_size_y x 4 x rate` (BGRA) |
| LiDAR | `points_per_second x 16` (점 하나 x, y, z, intensity 4개 x 4바이트) |
| 그 밖 (IMU, GNSS) | `200 x rate` |

```
속도 비율 = min(1, 측정 처리량 / 필요 데이터량)
예상 tick/s = 속도 비율 / fixed_delta_seconds
```

LiDAR는 모든 ray가 맞는다고 보고 계산하므로 상한입니다. 실제로는 하늘로 가는 ray가 돌아오지 않아 보통
절반 이하이고, 추정보다 빠르게 돕니다. 실제 속도는 서버의 렌더링 속도에도 제한되므로, 추정이 100%여도
서버가 느리면 실시간보다 느립니다.

## 대역폭 가이드

현재 config의 추정 데이터량(`fixed_delta_seconds` 0.05초)입니다. 실시간으로 돌리려면 이만큼의 실효
처리량이 필요합니다.

| config | 카메라 | LiDAR | 필요 데이터량 | 실시간에 필요한 처리량 |
|---|---|---|---|---|
| `010/mkz/wifi` | 320x240, 10 Hz | 64채널, 224000 pts/s | 6.7 MB/sim-s | 약 53 Mbit/s |
| `010/ioniq5/wifi` | 320x180, 10 Hz | 64채널, 224000 pts/s | 5.9 MB/sim-s | 약 47 Mbit/s |
| `010/wired_mkz` | 800x600, 매 tick | 32채널, 320000 pts/s | 43.5 MB/sim-s | 약 350 Mbit/s |
| `010/ioniq5/wired` | 1280x720 x 7, 10 Hz | 128채널, 4390000 pts/s | 328.3 MB/sim-s | 약 2630 Mbit/s |
| `010/ioniq5/wired` (1080p) | 1920x1080 x 7, 10 Hz | 128채널, 4390000 pts/s | 650.9 MB/sim-s | 약 5210 Mbit/s |
| `010/ioniq5/wired_rtsp_broadcast` (원격 PC 링크) | 1280x720 x 7 H.264, 각 4 Mbit/s | 128채널, 4390000 pts/s (TCP mux lidar 포트; `mux.lidar_transport` raw/zstd/draco) | 73.7 MB/sim-s (카메라 3.5; LiDAR raw 상한) | 약 590 Mbit/s (LiDAR 실측 raw ~250; zstd/draco면 훨씬 적음) |
| `916/wifi_model3` | 320x240, 10 Hz | 16채널, 112000 pts/s | 4.9 MB/sim-s | 약 39 Mbit/s |
| `916/wired_model3` | 800x600, 매 tick | 32채널, 320000 pts/s | 43.5 MB/sim-s | 약 350 Mbit/s |

LiDAR가 상한값이라 실제 필요량은 표보다 작습니다. `wired_*`는 유선 기가비트 연결이 필요합니다.
`ioniq5/wired`는 카메라 7대만으로도 약 258 MB/sim-s(약 2060 Mbit/s; 1920x1080이면 카메라만 약 581 MB/sim-s, 약 4645 Mbit/s)로 기가비트 한계를 넘습니다. 무선(약 66 Mbit/s)에서는
실시간의 약 2.5%(1080p 약 1.3%)로 돕니다.

`wired_rtsp_broadcast`는 브리지가 CARLA PC에서 돌아 2001의 원본 데이터(약 2630 Mbit/s)가 loopback에만 흐르고,
원격 PC로는 H.264 카메라(7대 합계 약 28 Mbit/s, `rtsp.bitrate_kbps`)와 sensor mux만 나갑니다.
mux는 **small(`mux.port`)** 과 **lidar(`mux.lidar_port`)** 두 TCP로 나뉘어 IMU/`/clock`이 LiDAR `sendall`에
막히지 않습니다. LiDAR는 `mux.lidar_transport`(`raw`/`zstd`/`draco`, ROS 2 `point_cloud_transport`)로
압축할 수 있습니다. LiDAR 행은 raw 상한이고 실제 점 수(스캔당 약 175000점 x 16 B x 10 Hz)로는 약
224 Mbit/s입니다. 링크가 그보다 느리면 stream 쪽 `ros2 topic hz .../lidar`가 10 Hz가 아니라 수 Hz로
떨어집니다. 무선에서는 LiDAR가 병목이므로 압축을 쓰거나 `points_per_second`/`sensor_tick`을 줄입니다.
이 모드에서 `carla_net_check --stream`은 CARLA PC에서 실행해야 의미가 있습니다([README publish(rtsp)](../README.md#3b-publish-rtsp)).

처리량이 부족할 때 줄일 항목(효과가 큰 순서):

1. **카메라 해상도:** 데이터량이 `가로 x 세로`에 비례합니다. 800x600 -> 320x240이면 1/6입니다.
2. `sensor_tick`**:** 카메라와 LiDAR를 매 tick(20 Hz) 대신 10 Hz(`0.1`)나 5 Hz(`0.2`)로 낮춥니다.
3. **LiDAR** `points_per_second`**,** `channels`**:** 점 수에 비례합니다. `rotation_frequency`는

   `1 / fixed_delta_seconds`로 유지합니다([LiDAR 설정 규칙](config.md#lidar-설정-규칙)).
4. **필요 없는 센서 제거:** `sensor_names`에서 뺍니다.

바꾼 뒤 `--stream --config <파일>`로 다시 추정합니다. 처리량을 바꾸지 않고 속도만 유지하려면
`fixed_delta_seconds`를 키우는 방법도 있지만, 제어 주기가 길어지므로 Autoware와 함께 쓸 때는 권하지
않습니다.

## 문제 해결

| 증상 | 원인과 해결 |
|---|---|
| `RPC port is not reachable` | 서버 꺼짐, 포트 다름, 방화벽. 서버에서 `CarlaUnreal.sh` 실행 확인 |
| `sensor data will NOT arrive: open TCP port 2001` | 서버 방화벽에서 `port + 1` 열기 |
| `carla Python package not found` | `install_carla_client.sh`로 클라이언트 설치. route/ping/TCP까지만 점검 |
| `cannot talk to this server` | 클라이언트·서버 버전 불일치. 클라이언트 교체 |
| `world is in synchronous mode` 경고 후 처리량이 매우 낮음 | 브리지를 끄고 다시 측정 |
| 처리량은 충분한데 브리지가 느림 | 서버 렌더링이 병목. 서버 GPU 부하 확인, 카메라 수 줄이기 |
| 브리지 로그에 `<센서>: no data for frame ...`이 반복됨 | `sensor_timeout` 안에 데이터가 오지 않음. 처리량 부족이면 위 대역폭 가이드대로 센서를 줄임 |
