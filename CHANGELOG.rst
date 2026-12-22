^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package kiapi_carla_bridge
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.4.1 (2026-12-22)
------------------
* Guest mode (``mode.operation: guest``): ROS topics are published under
  ``/carla/ego_vehicle/...``, and TF frames and message ``frame_id`` values use
  ``ego_vehicle``. The vehicle on the CARLA server keeps its ``role_name``
  (``guest_vehicle``), which stays different from the host vehicle. Run the guest in a
  ``ROS_DOMAIN_ID`` different from the host.

* LiDAR with ``sensors.<name>.channel_angles``: the ray_cast actors of the channel groups
  are spawned in one batch. Actors spawned one by one while another client keeps ticking,
  as in guest mode, could start on different frames and publish on alternating frames, so
  the merged ``PointCloud2`` on the LiDAR topic was never published and the
  bridge loop waited for it.

* ``carla_gui`` guest bridge card: select **mode** (``publish``/``subscribe``/``none``),
  **vehicle** and **config** (default ``mkz`` / ``wifi_guest``). With ``publish``, select
  the ego pose TF mode; with ``subscribe``, select the source (``autoware``/``teleop``) and,
  for ``teleop``, the vehicle ID. The mode selections start from the ``mode`` block of the
  chosen config. The **CARLA role_name** text input (default ``guest_vehicle``) sets the
  ``role_name`` of the guest vehicle on the CARLA server. The guest bridge does not start
  if this input is empty or equals the ``role_name`` of the spawn pose tab.

* Ego vehicle velocity: publish ``geometry_msgs/TwistStamped`` on
  ``/carla/<role_name>/velocity`` (default ``/carla/ego_vehicle/velocity``).
  ``header.frame_id`` is ``base_link``; ``twist.linear`` and ``twist.angular`` are in the
  vehicle body frame, and ``twist.linear.x`` is negative while reversing. Intended for
  consumers such as YABLOC ``input_vehicle_velocity``. Published also when ego odometry
  is not published (``mode.transform: subscribe``). On CARLA 0.10 the topic is also sent
  over the sensor mux small port. CARLA 0.10 and 0.9.16 bridges.

* Ego vehicle CARLA autopilot: parameter ``autopilot`` (default ``false``) and launch
  argument ``autopilot``. When enabled, the ego vehicle is registered with the Traffic
  Manager on ``tm_port`` and drives with CARLA autopilot, and ``vehicle_control_cmd`` is
  not applied. ``mode.transform: subscribe`` leaves autopilot off because ego physics is
  disabled. An attached vehicle has autopilot turned off when the bridge stops.
  The parameter can be changed while running with
  ``ros2 param set /carla_simple_bridge autopilot true`` or ``false``; turning it off
  applies ``vehicle_control_cmd`` again.

* ``carla_gui`` traffic tab: **ego 차량 autopilot** toggle, independent of the bridge
  config ``autopilot``. It switches autopilot on the ego vehicle on the server and sends
  the same value to a running bridge. Starting the bridge from the GUI passes the toggle
  state as ``autopilot:=true`` or ``autopilot:=false``.

* Teleoperation display object models: ``truck`` uses ``vehicle.ue4.chevrolet.impala``,
  ``pedestrian`` uses ``walker.pedestrian.0030``, ``unknown`` uses ``vehicle.dodge.charger``
  and ``bicycle`` uses ``vehicle.bh.crossbike``.
* Removed ``config/osm/kiapi_260107/lanelet2_map.osm.bak``.
* Image ``kiapi/carla_bridge:1.4.1``.

1.4.0 (2026-12-18)
------------------
* GNSS ``NavSatFix``: recompute lat/lon/alt from the sensor transform and OpenDRIVE
  ``geoReference`` (CARLA y negated). UE/CARLA server GNSS can omit that flip on UTM maps
  (KIAPI), so published fixes were south of the vector map while ``evaluate``/``direct``
  odometry matched. ``gnss`` / ``osm_based_gnss`` ``latest_fix`` use the corrected values;
  CARLA GNSS ``noise_*`` is not applied when the header is available. Docs and unit test
  updated.

* ``mode.publish.evaluate.truth_source``: ``carla`` (default, frame ``carla_truth``, CARLA XY)
  or ``osm_based_truth`` (frame ``osm_based_truth``, OSM local pose; needs
  ``mode.publish.map_projector_info``). Same evaluate TF tree
  (``map -> <truth> -> ego``) with selectable truth coordinates. ``wired_rtsp_broadcast.yaml``
  uses ``select: evaluate`` and ``truth_source: osm_based_truth``. Docs:
  ``docs/localization_modes.md``, ``docs/config.md``.

* RTSP chase camera ``rgb_chase`` on ``ioniq5`` broadcast/stream configs (pose matches spectator
  chase: 8 m behind, 3 m up, pitch −15°, FOV 90°, 1280×720). Path
  ``rtsp://…/carla/rgb_chase``; stream topic
  ``/carla/ego_vehicle/rgb_chase/image/compressed``.

* Docker: install ``ros-*-compressed-image-transport`` so RViz Image can use transport
  ``compressed`` on ``/carla/.../image`` from the RTSP stream node.
* Image ``kiapi/carla_bridge:1.4.0``.

1.3.0 (2026-12-16)
------------------
* RTSP / sensor mux TCP connection direction (NAT-friendly). Frame roles unchanged;
  only who **listens** vs **dials** changes. Launch override names stay ``listen`` / ``connect``.

  * Bridge (producer): ``mux.mode`` ``listen`` (default) or ``connect`` (dials ``mux.host``;
    usually also ``rtsp.url_host`` when MediaMTX is on the peer).
  * Stream (consumer): ``mux_mode`` ``connect`` (default) or ``listen`` (``mux_bind``;
    ``rtsp_host:=127.0.0.1`` when MediaMTX is local).
  * Launch overrides: bridge ``mux_mode``, ``mux_host``, ``rtsp_url_host``;
    stream ``mux_mode``, ``mux_bind``, ``rtsp_host`` / ``host:=``.

* Spawn pose GUI **Connection** tab (scenario-based; replaces Stream direction /
  Remote to CARLA / CARLA to Remote wording):

  * Bridge role ``CARLA client control`` (Case A, ports 2000/2001, DDS bridge) or
    ``Remote Connection`` (85xx RTSP/mux).
  * Remote Connection: **Mode** ``server`` (this PC listens) / ``client`` (dial
    **Server host IP**); **CARLA running** Y/N (N rejects bridge; RTSP stream only).
  * Launch map: server → ``mux_mode:=listen`` + MediaMTX; client + CARLA Y → bridge
    ``connect``; client + CARLA N → stream ``host:=`` Server host.
  * MediaMTX auto-start prefers local ``mediamtx`` binary, then docker compose;
    Mode server RTSP stream toggle shows a warning if :8554 cannot be opened.

* Scenarios (README §3):

  * **Case A** (LAN default): other PC = CARLA client control → bridge on 2001.
  * **Case B** (NAT): remote = Mode server + CARLA N + stream listen;
    CARLA PC = Mode client + CARLA Y + bridge dial to public IP.
  * **Case C** (LAN 85xx): CARLA = Mode server + CARLA Y + bridge listen;
    other PC = Mode client + CARLA N + stream dial.

* Config comments: ``wired_rtsp_broadcast.yaml`` ``mux.mode`` / ``mux.host``;
  ``wireless_rtsp_stream.yaml`` ``mux_mode`` / ``mux_bind``.
* Docs: README §3 Case A/B/C; ``docs/config.md``; ``docs/spawn_pose_gui.md``.
* Tests: producer ``connect`` + consumer ``listen`` downlink/uplink round-trip.

1.2.1 (2026-12-15)
------------------
* Sensor mux dual TCP channels so large LiDAR frames do not stall small topics on Wi‑Fi:

  * ``mux.port`` (default 8555, **small**): ``/clock``, ``/tf``, ``/tf_static``, IMU, GNSS,
    CameraInfo, odometry, vehicle_status; ``vehicle_control_cmd`` uplink.
  * ``mux.lidar_port`` (default 8556, **lidar**): ``PointCloud2`` only.
  * Stream side: ``mux_port`` / ``mux_lidar_port``; both connections required before the bridge
    sends non-latched downlink.

* LiDAR compression via ROS 2 ``point_cloud_transport`` (``PointCloudCodec``):

  * ``mux.lidar_transport``: ``raw`` | ``zstd`` | ``draco`` (code default ``zstd``). Chosen on the
    bridge only; stream decodes from ``CompressedPointCloud2.format`` and republishes
    ``PointCloud2`` for Autoware.
  * ``point_cloud_codec.py`` wraps ``point_cloud_transport_py``; depends on
    ``point_cloud_interfaces``, ``zstd_point_cloud_transport``, ``draco_point_cloud_transport``.

* ``config/010/ioniq5/wired_rtsp_broadcast.yaml`` (Wi‑Fi / remote stream budget):

  * ``mux.lidar_transport: draco``.
  * LiDAR ``points_per_second: 351200`` (was ``4390000``; original kept as comment) and
    ``rotation_frequency: 10.0`` (was ``20.0``) to raise remote ``ros2 topic hz`` on slow links.

* Docker: install ``ros-*-point-cloud-transport-py``, ``zstd`` / ``draco`` plugins in the image.
  Image ``kiapi/carla_bridge:1.2.1``.
* Spawn pose GUI: always ``source`` the colcon workspace when starting ROS commands so newly built
  overlay packages (e.g. ``point_cloud_transport_*``) are visible even if the GUI inherited a stale
  ``ROS_DISTRO`` environment.
* Docs: ``docs/config.md`` dual-port mux and ``lidar_transport``; README / ``network_check.md``
  updated for 8555/8556 and compression.
* Tests: DualMux routing and PCT encode/decode round-trip (skip if plugins missing).

1.2.0 (2026-12-15)
------------------
* RTSP broadcast for the CARLA 0.10.0 / 1.0 bridge, so a remote PC no longer needs CARLA's raw sensor
  stream (``ioniq5/wired`` needs about 2630 Mbit/s on port 2001):

  * ``rtsp.*``: RGB cameras go out as H.264 (x264enc, zerolatency) to MediaMTX,
    ``rtsp://<url_host>:8554/carla/<camera>``, about 4 Mbit/s per camera. ``publish_image`` keeps
    ``sensor_msgs/Image`` on the local DDS as well. Depth and semantic cameras always publish ``Image``.
  * The CARLA simulation stamp (sec, nanosec, frame) travels in an H.264 SEI per frame
    (``h264_sei.py``), so the remote ``CompressedImage`` stamp matches LiDAR and TF.
  * ``mux.*``: TCP sensor mux (port 8555) for LiDAR, IMU, GNSS, CameraInfo, ``/tf``, ``/tf_static``
    (re-sent to each new client), ``/clock``, odometry and vehicle_status as CDR; ``vehicle_control_cmd``
    comes back on it. Slow clients drop the oldest frames, the tick never waits.
  * The bridge refuses to start with ``rtsp.enable`` / ``mux.enable`` unless ``host`` is local, and if
    ``rtsp.port`` / ``mux.port`` collide with ``port``, ``port+1``, ``port+2`` or ``tm_port``.

* New ``carla_rtsp_stream_010`` (``kiapi_carla_rtsp_stream.launch.xml``) for the remote PC
  (**stream**): RTSP → ``/carla/<role>/<camera>/image/compressed`` (JPEG), mux → local DDS, local
  ``vehicle_control_cmd`` → bridge. No CARLA client or DDS between the hosts needed.
* Configs ``wired_rtsp_broadcast.yaml`` (**broadcast**, CARLA PC) and ``wireless_rtsp_stream.yaml``
  (**stream**, remote). Scripts ``docker_rtsp_*`` / ``run_rtsp_*`` follow the same suffix.
* Spawn pose GUI: bridge param ``wired_rtsp_broadcast`` forces ``host:=127.0.0.1`` and starts MediaMTX;
  **RTSP stream** card launches ``kiapi_carla_rtsp_stream.launch.xml``.
* ``/tf`` and ``/tf_static`` are published by plain publishers (same QoS as the tf2 broadcasters) so they
  can be routed to the mux.
* Docker: GStreamer packages in the image, ``mediamtx`` service and ``docker/mediamtx.yml`` (RTSP 8554
  only). Image ``kiapi/carla_bridge:1.2.0``.
* Docs: README "RTSP 송출과 원격 수신", ``docs/config.md`` transport parameters,
  ``docs/network_check.md`` ``wired_rtsp_broadcast`` bandwidth.

1.1.1 (2026-12-09)
------------------
* ``config/010/ioniq5/wired.yaml``: reduce all seven RGB cameras to 1280×720 (was 1920×1080; the
  1920×1080 values are kept as comments). Per camera 3.69 MB/frame instead of 8.3 MB/frame, so the
  wired link needs about 328 MB/sim-s (~2630 Mbit/s) instead of the higher 1080p estimate.
* ``docs/network_check.md``: update the ``010/ioniq5/wired`` row of the bandwidth guide and the
  wireless note to the new ``wired.yaml`` values (cameras 258.0 MB/sim-s, lidar 70.2 MB/sim-s).
* Docker image ``kiapi/carla_bridge:1.1.1``.

1.1.0 (2026-12-08)
------------------
* ``config/010/ioniq5/wired.yaml``: add Alpamayo2-Edge six-camera kit for NVIDIA PAI /
  PhysicalAI-AV layout (keep existing KIAPI ``rgb_front``, lidar, imu, gnss):

  * Cameras: ``rgb_cross_left`` (120°), ``rgb_front_wide`` (120°), ``rgb_cross_right`` (120°),
    ``rgb_rear_left`` (70°), ``rgb_rear_right`` (70°), ``rgb_front_tele`` (30°); 1920×1080, 10 Hz.
  * Extrinsics from PAI ``sensor_extrinsics.offline`` (clip ``ea7bbd31-…``, chunk 727): OpenCV +Z
    look direction → CARLA yaw/pitch; FLU → CARLA with ``R = -1.484``.
  * Ioniq5 mesh clearance: Alpamayo rig ``z += 0.233``; front trio ``x += 0.7`` (past roof lidar)
    and front ``z = 1.65``. Dump helper: ``hf/dump_pai_extrinsics_parquet.py``.
* Docker image ``kiapi/carla_bridge:1.1.0``.

1.0.0 (2026-12-01)
------------------
* First stable release of ``kiapi_carla_bridge`` for CARLA UE5 (1.0 / 0.10.0) and 0.9.16.

* CARLA 1.0 (UE5.8) on the same ``carla_010`` path as 0.10.0 (launch ``version:=010``; no third tree):

  * ``kiapi_carla_bridge.carla_010.client_compat``: ``is_ue5_client`` accepts ``0.10.x`` and ``1.x``
    (nightly ``1.0-<commit>`` suffixes stripped). All ``_010`` entry points (bridge, tracking camera,
    teleop/Autoware display, ``carla_gui``, net check, vehicle info, accel map, …) refuse other
    clients so a version mismatch does not ``bad_alloc`` on ``get_world()``.
  * ``scripts/install_carla_client.sh``: ``1.0 <carla-1.0-*.whl>`` (recommended), ``0.10.0 <wheel>``,
    or ``0.9.16`` from PyPI; one ``carla`` install at a time.
  * Docker default client is 1.0: ``Dockerfile`` ``ARG CARLA_VERSION=1.0``, compose
    ``CARLA_VERSION=${CARLA_VERSION:-1.0}``; still builds ``0.10.0`` (wheel) or ``0.9.16`` (PyPI) when
    the arg is set. Image ``kiapi/carla_bridge:1.0.0``.

* ``carla_gui`` (PyQt5, no ROS node; needs a UE5 client) run / spawn / traffic / weather for 1.0 and
  0.10.0:

  * **실행** tab (DPU-style cards): bridge (``mode`` transform/publish/subscribe/operation,
    vehicle+param → ``config/010/<vehicle>/<param>.yaml``; subscribe forces NPC 0), tracking camera,
    guest bridge, **teleop 표시**, Autoware 표시, net check, vehicle info. Display-only workflows use
    the teleop/Autoware cards without bridge subscribe.
  * Teleop card edits ``config/teleoperation/teleop_display.yaml`` live: ``display`` toggles,
    ``object_models`` (including multi-select ``car`` list), ``camera_mode``
    ``none``/``vehicle``/``infra``/``manual``, target ID, chase/top, **차량 추적** / **인프라 초점**,
    view adjust and free (manual) camera via ``ros2 param``.
  * Shared spectator: tracking / teleop / Autoware view pads; free camera sets the node to
    ``free`` / ``manual`` / ``none``; warn if another card already owns the spectator.
  * Spawn-pose: HD-map SHP, teleport/spawn, ego **vehicle lights** (``get_light_state`` /
    ``set_light_state``). **트래픽** tab: NPC list/resize and TM behavior (passive, no
    ``world.tick()``). **시간·날씨** tab: ``WeatherParameters`` and KST sun at map origin.

* Teleop display (``carla_teleop_display_010``, ``/teleoperation/teleop_display``): shows
  ``/server/display_out`` (``display_info_msgs``) on the UE5 server without ``world.tick()``:

  * Vehicles: one physics-off actor per ``vehicle_id`` (``role_name`` ``teleop_vehicle_<id>``),
    model from ``vehicle_models``; pose every message with ``ApplyTransform``; UTM52N cm → CARLA
    (OpenDRIVE geoReference or ``utm_origin``); road height; drop after ``stale_timeout`` (2 s).
  * Obstacles: vehicle detections risk-colored debug (0 green, 1 yellow, else red), infra gray;
    optional physics-off actors when ``display.object_actors`` (``teleop_display_object``).
    ``object_models`` by type (``null`` = box only); ``car`` picks the closest L×W×H from a list.
    On spawn, color is a random ``recommended_values`` entry (same idea as traffic NPCs) instead of
    default black. Cap ``max_object_actors`` (80).
  * Camera: ``vehicle`` (chase/top), ``infra`` (``infra_cameras``), ``none``/``manual``. YAML
    hot-reload every 0.5 s (GUI toggles write the same file); invalid file keeps the previous
    config. Actors destroyed by another client or left from a prior run are cleared and respawned.

0.7.0 (2026-11-20)
------------------
* ``config/010`` layout is now ``<vehicle>/<param>.yaml`` (e.g. ``ioniq5/default.yaml``,
  ``mkz/wifi.yaml``). Launch ``network`` default is ``default`` (no sensors); ``wifi`` / ``wired``
  keep the previous sensor kits. Guest uses ``<vehicle>/<network>_guest.yaml``
  (``mkz/wifi_guest.yaml`` with ``network:=wifi``).
* Default ``default.yaml`` for every blueprint on the 0.10.0 server (ioniq5, mkz, mustang, patrol,
  avante, …): host ``192.168.13.45``, KIAPI map, empty sensor kit. Do not set ``sensor_names: []``
  (ROS 2 leaves empty arrays uninitialized); omit ``sensor_names`` / ``sensors`` instead. Bridge
  treats an uninitialized ``sensor_names`` as no sensors.
* ``carla_gui`` run tab: two combos **vehicle** and **param** (replaces the flat config name list);
  ``params_file`` points at ``config/010/<vehicle>/<param>.yaml``.
* ``carla_gui`` spawn-pose tab: ego **vehicle lights** test (``get_light_state`` / ``set_light_state``;
  Position, LowBeam, blinkers, …). Hazard is LeftBlinker|RightBlinker (no separate CARLA flag).
* Docker image ``kiapi/carla_bridge:0.7.0``.

0.6.0 (2026-11-13)
------------------
* ``carla_gui`` **트래픽** tab (CARLA 0.10.0): list/resize all server NPC vehicles (``role_name``
  ``autopilot``, including bridge-spawned) and walkers; apply Traffic Manager behavior (absolute
  target speed km/h via ``set_desired_speed``, following distance, lane change, ignore
  lights/vehicles/walkers); button tooltips; manual spawn at the map pose. Shared helpers in
  ``traffic_params.py`` / ``traffic_control.py``; ``Traffic`` gains list/set_count/spawn_at/
  apply_behavior/clear for the GUI (passive, no world tick).
* Traffic GUI fix: defer TM connect so the bridge can be TM-Server; if the GUI already owns TM,
  enable TM sync when the world becomes sync; re-register ``set_autopilot`` after passive batch
  spawn and before applying behavior so NPC cars move and 전역/선택 적용 take effect.
* Traffic speed: pass km/h to ``set_desired_speed`` (TM expects speed-limit units, not m/s).
* ioniq5 LiDAR aligned to the real vehicle rosbags (``reference/ioniq5/rosbag/case_3`` - ``case_8``):
  mount ``[-0.284, 0.0, 2.095, 0.27, -1.05, 0.0]`` (2.117 m above the road, 1.05 deg nose down, 0.27 deg
  roll) and the 128 VLS-128 elevations in ``wifi_ioniq5``, ``wired_ioniq5`` and ``wifi_ioniq5_lidar``.
  ``wired_ioniq5`` uses the real density (``points_per_second: 4390000``, 0.21 deg azimuth step).
  The calibration is in ``config/010/ioniq5_lidar_calibration.yaml``.
* ``sensors.<name>.channel_angles`` (CARLA 0.10.0, ``sensor.lidar.ray_cast``): a nonuniform elevation
  table, spawned as one ray_cast actor per evenly spaced channel group (single-channel actors for the
  rest) at the same mount and published as one ``PointCloud2`` (``CompositeLidarSensor``).
* ``ego_collisions`` (CARLA 0.10.0, default ``true``): ``false`` turns off the ego vehicle collisions.
  The ioniq5 configs use it because the roof housing of the ``vehicle.kiapi.ioniq5`` mesh blocked the
  lidar (no far points at -20..+20 deg ahead). An attached vehicle gets its collisions back on shutdown.
* New tool ``carla_lidar_calibrate_010``: ``bag`` fits the ground plane in rosbags to get the lidar
  mount pose and channel table, prints a report and a config snippet, writes a calibration file
  (``--output``) and patches configs keeping their comments (``--write``); ``live`` compares a bridge
  lidar topic with the calibration file (PASS/FAIL, exit 0/2).
* Docker image ``kiapi/carla_bridge:0.6.0`` (``rosbag2_py`` with the sqlite3 storage and
  ``rosidl_runtime_py`` for ``carla_lidar_calibrate_010`` come with ``ros-base``).

0.5.0 (2026-11-10)
------------------
* Bridge mode moved into one config block ``mode``. Every option keeps its settings in the config and
  select keys pick one; only the selected blocks are read and validated:

  * ``mode.operation``: ``own``, ``attach``, ``passive_attach``, ``guest`` (replaces ``passive`` and
    ``attach``). ``mode.attach.sensors`` and ``mode.attach.timeout`` replace ``attach_sensors`` and
    ``attach_timeout``.
  * ``mode.transform``: ``publish``, ``subscribe``, ``none``.
  * ``mode.publish.select``: ``direct``, ``evaluate``, ``gnss``, ``osm_based_gnss``, ``truth_utm``,
    ``osm_based_truth`` (replaces ``publish_tf_mode``); ``mode.publish.map_projector_info`` replaces
    ``map_projector_info``. ``none`` is now ``mode.transform none``.
  * ``mode.subscribe.select``: ``autoware``, ``teleop``, with ``stale_timeout``, ``z_offset`` and the
    settings of each source.

* ``mode.transform subscribe`` (CARLA 0.10.0): the bridge moves its ego vehicle to an external pose and
  keeps publishing the sensors. Physics is off and the pose is applied with ``set_transform`` every tick
  (before ``world.tick()`` when ticking, after ``wait_for_tick()`` when passive). No ego odometry, no
  ego pose TF, ``vehicle_control_cmd`` is not subscribed. Poses older than ``stale_timeout`` are not
  applied; an attached vehicle gets its physics back on shutdown. The 0.9.16 bridge rejects it.

  * ``autoware``: ``/localization/kinematic_state`` (``nav_msgs/Odometry`` in ``map``) through
    ``geo.MapToCarla`` (``map_frame`` ``osm``/``utm``/``carla``, ``map_projector_info``,
    ``grid_convergence``, ``offset_x``).
  * ``teleop``: ``/server/display_out`` (``display_info_msgs``), the vehicle with ``vehicle_id``, UTM52N
    to CARLA like the teleop display (``offset_x``, ``heading_offset_deg``, ``utm_origin``).

* New ``kiapi_carla_bridge.modes`` (``resolve_modes``, ``describe``; shared by both CARLA versions) and
  ``carla_010.bridge.external_pose``. The start log shows the selected modes.
* Launch: new arguments ``operation_mode``, ``transform_mode``, ``publish_mode``, ``subscribe_source``,
  ``vehicle_id``; ``attach_sensors`` now sets ``mode.attach.sensors``. ``operation_mode:=guest`` reads the
  ``_guest`` config, defaults ``namespace`` to ``guest`` and ``tracking_camera`` to false, and forces
  ``mode.operation guest`` and no NPCs.
* Removed without compatibility: the parameters ``passive``, ``attach``, ``attach_sensors``,
  ``attach_timeout``, ``publish_tf_mode`` and ``map_projector_info``, the launch arguments ``is_guest``,
  ``passive``, ``attach`` and ``publish_tf_mode``, and ``kiapi_carla_bridge_guest.launch.xml``. All configs
  in ``config/010`` and ``config/916`` use the ``mode`` block.
* ``carla_autoware_display_010``: ``map_projector_info`` defaults to the config's
  ``mode.subscribe.autoware.map_projector_info``; the launch argument still overrides it.
* ``carla_gui``: the bridge card's ``attach`` toggle is replaced by mode selections (operation ``own``/
  ``attach``/``passive_attach``, transform, publish option, subscribe source and teleop ID). They start from
  the ``mode`` block of the chosen vehicle config, and only changed ones become launch arguments; options
  that don't apply to the selected transform are disabled. The guest card uses ``operation_mode:=guest``.
* ``carla_autoware_display_010``: Autoware RViz colors. The trajectory velocity color goes from
  ``color_min`` 63,46,227 over ``color_mid`` 32,138,174 to ``color_max`` 0,230,120 (``style.trajectory``) as the
  tier4 planning RViz plugin, and ``trajectory_max_speed`` defaults to 10.8 km/h (its ``Color Border Vel Max``
  3 m/s). New ``route_topic`` (default: the diffusion planner ``debug/route_marker``): its lane bounds
  (LINE_STRIP ``lane_lb`` / ``lane_rb``, parameter ``route_namespaces``) are drawn in yellow-orange 230,166,0
  (display item and style ``route_bounds``, ``route_rate_hz``). Depends on ``visualization_msgs``.
* ``carla_autoware_display_010``: ``trajectory_topic`` defaults to ``/planning/trajectory`` (the planning
  output followed by the control); current Autoware no longer publishes ``/planning/scenario_planning/trajectory``.
  Warns when a subscribed topic has no publisher 5 s after the start.
* ``carla_autoware_display_010``: new ``style`` section in the display config (reread at runtime):
  thickness, arrow size and color of the text, ego heading and trail, object boxes and arrows, trajectory,
  its bounds and stop point, the stationary color factor, and ``line`` ``solid`` / ``dashed`` / ``dotted``
  (``dash`` / ``gap`` in meters) for the ego trail, trajectory and bounds. The defaults draw as before.
* ``carla_gui``: new ``Autoware 표시`` run card (``kiapi_carla_autoware_display.launch.xml``): display config
  file, ``map_frame`` (default from the config's ``mode.subscribe.autoware.map_frame``), camera mode
  ``none``/``ego`` and view applied at runtime, view adjust and free camera buttons (switching the node to
  ``none``). Starting a card whose camera follows a vehicle now also warns when another card moves the
  spectator.
* ``carla_gui``: new ``시간·날씨`` tab (``carla_010.gui.time_weather``). Reads the server weather on connect,
  sets every ``WeatherParameters`` value with sliders (applied 0.2 s after a change, or with ``적용``), loads
  the ``carla.WeatherParameters`` presets, and computes the sun altitude/azimuth of a date and time (KST) at
  the map origin, optionally advancing the time at 1x to 3600x. The CARLA azimuth is the true bearing plus an
  adjustable offset (default 90 deg, not documented by CARLA).
* Docker image ``kiapi/carla_bridge:0.5.0`` (``visualization_msgs`` comes with ``ros-base``).

0.4.0 (2026-11-09)
------------------
* New ``carla_autoware_display_010`` (``kiapi_carla_autoware_display.launch.xml``, node
  ``/autoware/autoware_display``): shows an Autoware vehicle in a CARLA 0.10.0 server as a digital twin,
  without ticking it and without the bridge.

  * Inputs: ``/localization/kinematic_state`` (``nav_msgs/Odometry``),
    ``/perception/object_recognition/tracking/objects`` (``autoware_perception_msgs/TrackedObjects``) and
    ``/planning/scenario_planning/trajectory`` (``autoware_planning_msgs/Trajectory``), all in ``map``.
    A topic set to ``none`` is not subscribed.
  * ``map_frame``: ``osm`` (LocalCartesianUTM of ``map_projector_info``, default), ``utm`` or ``carla``.
    The map pose goes back to CARLA with the OpenDRIVE header (or ``utm_origin``); grid convergence is
    added back to the yaw (``grid_convergence``). Height comes from the road surface plus ``z_offset``.
  * Ego: one physics-off actor (``role_name`` ``autoware_display_ego``, ``vehicle.kiapi.ioniq5``,
    ``offset_x`` from ``base_link`` to the actor origin), with optional label, heading arrow and trail.
  * Tracked objects: debug boxes colored by class with velocity arrows, labels and dimmed stationary
    objects, and optionally one physics-off actor per object (blueprint per class, up to
    ``max_object_actors``), placed so the box center matches and the bottom is on the road.
  * Local trajectory: line colored by speed, stop point bar, optional speed labels and width bounds.
  * Stale ego (``stale_timeout``) and objects (``object_stale_timeout``) are removed; actors left by a
    previous run are destroyed at start, and all actors on shutdown.
  * ``camera_mode``: ``ego`` follows the ego with the tracking camera views (``chase``/``top``),
    ``none`` leaves the spectator alone.
  * ``config/autoware/autoware_display.yaml``: ``display`` items on/off, ``ego_model``,
    ``object_models`` and ``object_colors`` per class. Reread when it changes; an invalid file keeps
    the previous config. Unknown blueprints on the server fall back to debug boxes.

* ``geo.MapToCarla``: Autoware map (``osm``/``utm``/``carla``) point and pose to CARLA, the inverse of
  the bridge's UTM output. ``UtmProjector.to_geodetic`` added.
* ``teleoperation.display_config._display`` takes the default ``display`` items as an argument.
* Depends on ``autoware_perception_msgs`` and ``autoware_planning_msgs``.
* Docker image ``kiapi/carla_bridge:0.4.0`` installs ``ros-humble-autoware-perception-msgs`` and
  ``ros-humble-autoware-planning-msgs``.

0.3.0 (2026-11-09)
------------------
* New ``carla_teleop_display_010`` (``kiapi_carla_teleop_display.launch.xml``, node
  ``/teleoperation/teleop_display``): shows ``/server/display_out`` (``display_info_msgs``) in a CARLA
  0.10.0 server without ticking it.

  * One physics-off actor per ``vehicle_id`` (``role_name`` ``teleop_vehicle_<id>``), placed from
    UTM52N with the OpenDRIVE header (or ``utm_origin``) on the road surface, destroyed after
    ``stale_timeout``; actors removed by someone else are respawned.
  * Obstacles as debug boxes, arrows and labels: vehicle detections colored by risk level, infra
    detections gray. Optional heading arrow, waypoints, risk range and infra detection range.
  * ``camera_mode``: ``vehicle`` follows ``camera_target_id`` with the tracking camera views,
    ``infra`` looks down on an infra, ``none``/``manual`` leave the spectator alone.
  * ``config/teleoperation/teleop_display.yaml``: ``display`` items on/off (bool), blueprint,
    ``offset_x`` and color per ``vehicle_id``, camera pose per ``infra_id``. Reread when it changes;
    an invalid file keeps the previous config.
  * Depends on ``display_info_msgs``.

* Tracking camera (010): ``view: free`` leaves the spectator alone, and ``view_yaw_offset`` orbits the
  chase view around the vehicle / rotates the top view. View parameters are validated
  (``top_height`` > 0, ``chase_distance`` >= 0, ``|chase_pitch|`` <= 89, finite numbers).
* View defaults (``view``, ``camera_view``, ``chase_*``, ``top_*``, ``view_yaw_offset``) are in each
  ``config/010/<network>_<vehicle>.yaml``. The view arguments of ``kiapi_carla_tracking_camera.launch.xml``,
  ``kiapi_carla_teleop_display.launch.xml`` and ``tracking_view`` of ``kiapi_carla_bridge.launch.xml``
  now default to the config file and override it only when given. ``carla_simple_tracking_camera``
  (916) also defaults to ``chase``.
* ``carla_gui`` run tab:

  * New ``teleop 표시`` card: display config file, camera mode/ID/view (applied at runtime).
  * ``트래킹 카메라`` and ``teleop 표시`` cards: view adjust buttons (orbit, height, distance, pitch,
    reset to the vehicle's config file) applied at runtime with ``ros2 param load``, and free camera
    arrow buttons that move the spectator directly (switching the node to ``free`` / ``manual``).
  * Warns when the tracking camera and the teleop display camera would both move the spectator.

* ``carla_spawn_pose_gui_010`` renamed to ``carla_gui``, and the ``kiapi_carla_bridge.launch.xml``
  argument ``spawn_pose_gui`` to ``gui``. The GUI still needs CARLA 0.10.0.
* ``scripts/carla_gui.sh`` runs ``carla_gui`` from the source tree without a ROS environment or a
  build, after checking its Python modules.
* Docker image ``kiapi/carla_bridge:0.3.0`` also builds ``display_info_msgs`` from the additional build
  context ``display_info_msgs`` (``carla_ws/src/display_info_msgs``, set by ``docker/compose.yaml``).

0.2.0 (2026-10-30)
------------------
* ``Dockerfile`` and ``docker/compose.yaml``: image ``kiapi/carla_bridge:0.2.0`` with ROS 2 Humble,
  the carla client (``CARLA_VERSION`` 0.10.0 from a wheel in ``docker/``, or 0.9.16 from PyPI),
  ``carla_msgs`` and ``carla_common`` (ros-bridge commits of carla_ws) and this package; host network
  and IPC, CycloneDDS, X11 for the spawn pose GUI.
* Python modules are grouped by CARLA version and role: ``kiapi_carla_bridge.carla_<916|010>.bridge``
  (bridge node, sensors, traffic, tracking camera), ``.gui`` (spawn pose GUI, 0.10.0 only) and
  ``.tool`` (teleop, net check, vehicle info, accel/steer map), for example
  ``kiapi_carla_bridge.carla_010.bridge_node`` is now ``kiapi_carla_bridge.carla_010.bridge.bridge_node``.
  Executable names are unchanged.
* New ``carla_spawn_pose_gui_010`` (PyQt5, no ROS): draws HD map shapefiles in CARLA coordinates with
  the server spawn points and the ego vehicle, picks a spawn point or places a pose by hand (optionally
  snapped to the nearest ``A2_LINK`` lane), and teleports the ego vehicle there or spawns it with a
  blueprint chosen from the server's vehicle list. ``--config`` reads ``host``, ``port``, ``timeout``,
  ``role_name`` and ``vehicle_filter`` from a bridge config. Needs ``python3-pyqt5``,
  ``python3-psutil`` and ``geopandas``.

  * HD maps come from ``maps/`` (NGII ``(B110)정밀도로지도_*``, installed to
    ``share/kiapi_carla_bridge/maps``): an "HD 맵" combo box lists every shapefile directory (KIAPI by
    default), with ``--maps-dir``, ``--map`` and ``--shp-dir``. Prefixed file names, the NT/RM/SF schema
    and non-UTM52N shapefiles are read too.
  * With "화면 안 모든 HD 맵" (on by default) every other map in view is loaded in the background and
    drawn as well; zoomed out (below 0.3 px/m, minimum 0.003 px/m) simplified line layers are drawn.
  * The "실행" tab starts and stops the bridge, tracking camera, guest bridge, ``carla_net_check_010``
    and ``carla_vehicle_info_010`` like the teleoperation DPU launcher (SIGINT, then SIGTERM and
    SIGKILL), shows their logs and detects the same commands started outside the GUI.
  * ``kiapi_carla_bridge.launch.xml spawn_pose_gui:=true`` opens it next to the bridge (0.10.0 only).
* New tool ``carla_steer_map_010``: constant-radius circles on a ring road (KIAPI circular track) at
  several speeds, giving the speed dependent ``steering_curve_ratio`` of ``carla_vehicle_interface``.
  ``vehicle.kiapi.ioniq5`` needs 0.954 at 10 km/h, 0.643 at 60 km/h and 0.518 at 80 km/h (the same on
  all lanes, R = 47.4 .. 79.6 m).
* ``kiapi_carla_bridge.launch.xml`` selects the config with ``version`` (``010`` | ``916``),
  ``network`` (``wifi`` | ``wired``), ``vehicle`` (``mkz`` | ``ioniq5`` | ``model3``) and
  ``is_guest`` instead of ``carla_version`` and ``config``, and loads
  ``config/<version>/<network>_<vehicle>[_guest].yaml``. For example ``config:=wired_mkz`` is now
  ``network:=wired``, ``carla_version:=916`` is ``version:=916``. The default ``vehicle`` is
  ``ioniq5``; ``version:=916`` needs ``vehicle:=model3`` and ``is_guest:=true`` needs ``vehicle:=mkz``.

  * ``is_guest:=true`` does what ``kiapi_carla_bridge_guest.launch.xml`` did (forced ``passive``,
    ``attach`` and no NPC traffic) and also turns the tracking
    camera off by default. ``kiapi_carla_bridge_guest.launch.xml`` now only includes
    ``kiapi_carla_bridge.launch.xml`` with ``is_guest:=true``.
  * New argument ``namespace`` (default ``guest`` with ``is_guest:=true``, else none) for the bridge
    and tracking camera nodes, instead of the ``node_name`` of the guest launch file, whose node
    ``carla_simple_bridge_guest`` is now ``/guest/carla_simple_bridge``. The topics are absolute
    and do not move.
  * New argument ``spawn_point_index``.
  * ``kiapi_carla_tracking_camera.launch.xml`` takes ``version``, ``network`` (default ``wired``)
    and ``vehicle`` as well.

* Guest mode for CARLA 0.10.0: ``kiapi_carla_bridge_guest.launch.xml`` with
  ``config/010/wifi_mkz_guest.yaml`` adds an own vehicle (``guest_vehicle``) with the ``wifi_mkz``
  sensors to a server that another bridge is already ticking. The launch file always sets
  ``passive: true``, ``attach: false`` and no NPC traffic, and has a ``node_name`` argument.
  Guide in ``docs/guest_mode.md``.
* Korean guides in ``docs/``: ``config.md`` (config files and all parameters),
  ``localization_modes.md`` (``publish_tf_mode``), ``accel_brake_map.md`` (``carla_accel_map_010`` and
  Autoware) and ``network_check.md`` (``carla_net_check``). The README keeps a summary and links;
  its outdated bandwidth figures were replaced by the ``config_demand`` estimates in
  ``network_check.md``.
* Build type ``ament_cmake`` (``CMakeLists.txt``) instead of ``ament_python`` (``setup.py``,
  ``setup.cfg`` and ``resource/`` removed). The Python package is installed with
  ``ament_python_install_package``; the executables in ``lib/kiapi_carla_bridge`` are generated
  from ``KIAPI_CARLA_EXECUTABLES`` and keep their names. Switching needs a clean build:
  ``rm -rf build/kiapi_carla_bridge install/kiapi_carla_bridge``.
* Launch files renamed: ``carla_simple_bridge.launch.xml`` -> ``kiapi_carla_bridge.launch.xml``,
  ``carla_simple_teleop.launch.xml`` -> ``kiapi_carla_teleop.launch.xml``,
  ``carla_simple_tracking_camera.launch.xml`` -> ``kiapi_carla_tracking_camera.launch.xml``.
* ``publish_tf_mode: truth_utm`` and ``osm_based_truth`` (0.10.0 and 0.9.16): like ``gnss`` and
  ``osm_based_gnss``, but the position is the CARLA ground truth of the snapshot instead of the
  GNSS fix. Always the current frame, no GNSS sensor needed, no GNSS noise. The location is
  converted with the ``geoReference`` proj string and ``offset`` of the OpenDRIVE header (KIAPI:
  ``+proj=utm +zone=52``, within 1-3 cm of the GNSS fix); the carla client cannot parse such geo
  references, so ``carla.Map.transform_to_geolocation`` is only the fallback for maps without one.
* In synchronous mode odometry, TF and vehicle status are published right after the tick, before
  the camera and LiDAR data of the frame. The GNSS based modes first wait only for the GNSS
  measurement of the frame.
* Configs moved into one directory per CARLA version, ``config/<carla_version>/``, and renamed to
  ``<network>_<vehicle>.yaml``. The launch files load ``config/$(carla_version)/$(config).yaml``.

  * ``params.yaml`` -> ``916/wired_model3.yaml``, ``params_wifi.yaml`` -> ``916/wifi_model3.yaml``
  * ``params_010.yaml`` -> ``010/wired_mkz.yaml``, ``params_010_wifi.yaml`` -> ``010/wifi_ioniq5.yaml``
  * New ``010/wifi_mkz.yaml``: ``wifi_ioniq5`` with ``vehicle.lincoln.mkz``, the new default config
    of ``carla_version:=010``. The ``vehicle.kiapi.*`` blueprints fail to spawn on the current
    0.10.0 server.
  * New ``010/wired_ioniq5.yaml``.
  * ``carla_net_check`` and ``carla_net_check_010`` estimate the configs of their version directory.

* ``010/wifi_*.yaml`` (formerly ``params_010_wifi.yaml``):

  * Loads the ``KIAPI`` map with ``spawn_point_index`` 15 instead of ``Town10HD_Opt``
    (``010/wired_mkz.yaml`` still uses ``Town10HD_Opt``).
  * Denser sensors: LiDAR with 64 channels, 224000 points/s, 75 m range and -24.8 deg lower FOV,
    and both the camera and the LiDAR at 10 Hz (``sensor_tick: 0.1``). This is about 3-5 MB per
    simulated second, much more than ``916/wifi_model3.yaml``.

0.1.1 (2026-10-28)
------------------
* Moved the CARLA 0.9.16 implementation into the Python subpackage
  ``kiapi_carla_bridge.carla_916``. Executable names and topics are unchanged.
* CARLA 0.10.0 (UE5) support in ``kiapi_carla_bridge.carla_010`` with the executables
  ``carla_simple_bridge_node_010``, ``carla_simple_tracking_camera_010`` and
  ``carla_net_check_010``, and the configs ``params_010.yaml`` and ``params_010_wifi.yaml``
  (``Town10HD_Opt``, ``vehicle.lincoln.mkz``).

  * All ``_010`` executables refuse to run with a non-0.10 carla client (the 0.9.16 client
    aborts with ``std::bad_alloc`` against a 0.10 server).
  * NPC spawning is skipped with a warning when the server has no matching vehicle, walker or
    walker controller blueprints.

* ``carla_vehicle_info_010``: measures bounding box, wheel size, rear axle position and the
  steer-to-wheel-angle response of a vehicle by driving low-speed circles (0.10.0 reports zero
  wheel locations and steer angles) and writes Autoware ``vehicle_info`` parameters.
* ``carla_accel_map_010``: measures Autoware ``accel_map.csv`` and ``brake_map.csv`` of a 0.10.0
  vehicle with throttle and brake sweeps on a lane-following test vehicle. The 0.10.0 MKZ does
  not start below about throttle 0.25, which the 0.9.x maps of ``autoware_carla_interface``
  do not reflect.

  * Columns are the median of 0.25 s speed differences around the column speed, so gear
    shifts and curves do not produce outliers; columns a sweep does not pass are measured by
    holding the pedal at that speed.
  * The tables are made strictly monotonic in the pedal so that the converter can invert them.
  * Runs are repeated at another spawn point after a collision or lane departure.

* README: Autoware integration (``carla_vehicle_interface`` of
  ``carla_v0_10_0_lincoln_mkz_vehicle_launch`` uses the bridge topics directly; not to be run
  together with ``autoware_carla_interface``) and 0.10.0 differences (maps, vehicles, walkers,
  Chaos physics, Python API quirks).
* Launch files take ``carla_version`` (``010`` | ``916``). The default is now ``010``; use
  ``carla_version:=916`` for a CARLA 0.9.16 server.
* ``scripts/install_carla_client.sh`` switches the carla Python client in ``~/.local`` between
  0.9.16 (PyPI) and 0.10.0 (wheel from the server package).
* ``publish_tf_mode: gnss`` (0.10.0 and 0.9.16): publishes ``map -> ego_vehicle`` with ``map``
  in UTM zone 52N (EPSG:32652). The position is the GNSS sensor fix with the sensor mount offset
  removed, the orientation is the CARLA orientation rotated by the UTM grid convergence.
  Requires a ``sensor.other.gnss`` sensor and ``python3-pyproj``.
* ``publish_tf_mode: osm_based_gnss``: like ``gnss``, but ``map`` is the local frame of a
  lanelet2/OSM map. The new parameter ``map_projector_info`` points to an Autoware
  ``map_projector_info.yaml`` (``LocalCartesianUTM`` only; relative paths are resolved against
  ``share/kiapi_carla_bridge/config``). The configs use the installed
  ``config/osm/kiapi_260107/map_projector_info.yaml``, whose origin altitude is set to 47.0 m to
  match ``lanelet2_map.osm`` and ``pointcloud_map.pcd`` (both lowered by 47 m).
* The bridge publishes odometry, TF and vehicle status after the sensor data of the frame.

0.1.0 (2026-10-23)
------------------
* Initial release for CARLA 0.9.16 and ROS 2 Humble.
* ``carla_simple_bridge_node``: connects to a remote CARLA server, spawns the ego vehicle and
  sensors, and owns the tick in synchronous mode.

  * Publishes ``/clock``, odometry, vehicle status, TF and ``sensor_msgs``
    (RGB/depth/semantic camera, LiDAR, IMU, GNSS).
  * Applies ``carla_msgs/CarlaEgoVehicleControl`` commands, brakes after ``cmd_timeout``.
  * Optional NPC vehicles and walkers through the Traffic Manager.
  * Passive mode (follow the ticks of another client), attach mode (use an existing vehicle by
    ``role_name``, spawned or existing sensors) and ``enable_control`` switch.
  * ``publish_tf_mode``: ``direct`` (``map -> ego_vehicle``), ``evaluate``
    (``map -> carla_truth -> ego_vehicle``) or ``none``.
  * Cleans up spawned actors and restores asynchronous mode on shutdown.

* ``carla_simple_teleop``: keyboard teleop (W/S/A/D, space, Q) replacing ``manual_control.py``.
* ``carla_simple_tracking_camera``: moves the CARLA spectator with the ego vehicle
  (``top`` or ``chase`` view, parameters changeable at runtime); also started by the bridge
  launch with ``tracking_camera:=true``.
* ``carla_net_check``: route, ping, TCP port, RPC latency and sensor throughput check with a
  simulation speed estimate per config.
* XML launch files ``carla_simple_bridge.launch.xml``, ``carla_simple_teleop.launch.xml`` and
  ``carla_simple_tracking_camera.launch.xml``.
* Configs ``params.yaml`` and low-bandwidth ``params_wifi.yaml``.
* Fixes during development:

  * Sensor wait no longer stalls for ``sensor_timeout`` after late data from an earlier frame.
  * LiDAR in ``params_wifi.yaml`` uses ``rotation_frequency`` 20 so each message is a full
    360 degree scan instead of alternating half sweeps.
  * Detect an ego vehicle destroyed by another client (``Actor.is_alive`` is cached).
  * Boolean launch arguments passed as strings are parsed correctly.
  * Launch arguments override the config file only when given, so values such as
    ``num_vehicles`` in ``params_wifi.yaml`` take effect.
  * A second SIGINT (Ctrl+C under ``ros2 launch``) no longer interrupts the cleanup and leaves
    the vehicle and sensors on the server.
  * Tracking camera follows the newest vehicle with the ``role_name`` (it can start before the
    bridge spawns its vehicle) and switches to the new world after a map reload.
