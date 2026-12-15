"""
Autoware display for kiapi_carla_bridge (CARLA 0.10.0): a digital twin of a (real) Autoware vehicle.

Shows in CARLA:
  ego:        /localization/kinematic_state (nav_msgs/Odometry, base_link = rear axle) as one physics-off
              actor (role_name autoware_display_ego), moved with every message
  objects:    /perception/object_recognition/tracking/objects (autoware_perception_msgs/TrackedObjects) as
              debug boxes, heading arrows and labels colored by classification, plus one physics-off actor
              per object_id with the blueprint of its classification
  trajectory: /planning/trajectory (autoware_planning_msgs/Trajectory, the planning output followed by the
              control) as a debug line on the road, colored by velocity as in the Autoware RViz, with the stop point
  route:      lane bounds of the diffusion planner route (visualization_msgs/MarkerArray, LINE_STRIP markers
              lane_lb / lane_rb of debug/route_marker) as yellow-orange lines
  spectator:  camera_mode ego follows the ego vehicle (chase or top view), none leaves it alone
Each item can be switched off in the display section of the display config, which is reread when it changes.

Poses are in the Autoware map frame and converted with map_frame (geo.MapToCarla): osm (lanelet2 map of
map_projector_info), utm (UTM52N) or carla (CARLA world in ROS convention). z is the road surface below.

It never ticks the world, so it runs alone on an asynchronous server or next to a client that ticks. The camera
follows the server ticks (wait_for_tick); do not run it together with another spectator camera.

Camera parameters can be changed at runtime, e.g.
  ros2 param set /autoware/autoware_display camera_mode ego
  ros2 param set /autoware/autoware_display camera_view top
"""

import math
import os
import signal
import threading
import time

import carla

from ament_index_python.packages import get_package_share_directory
import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy
import yaml

from autoware_perception_msgs.msg import Shape, TrackedObjectKinematics, TrackedObjects
from autoware_planning_msgs.msg import Trajectory
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray

from kiapi_carla_bridge.carla_010.autoware.display_config import AutowareDisplayConfig, label_name
from kiapi_carla_bridge.carla_010.bridge.tracking_camera import camera_transform
from kiapi_carla_bridge.carla_010.bridge.view_params import VIEW_NUMBERS, view_param_error
from kiapi_carla_bridge.geo import (MAP_FRAMES, MapToCarla, UtmProjector, UtmToCarla, load_map_projector_info,
                                    load_opendrive_georeference, quaternion_yaw)

SpawnActor = carla.command.SpawnActor
SetSimulatePhysics = carla.command.SetSimulatePhysics
ApplyTransform = carla.command.ApplyTransform
DestroyActor = carla.command.DestroyActor
FutureActor = carla.command.FutureActor

CAMERA_MODES = ('none', 'ego')
CAMERA_VIEWS = ('chase', 'top')
MAP_FRAME_ID = 'map'
ROLE_PREFIX = 'autoware_display_'
EGO_ROLE = ROLE_PREFIX + 'ego'
OBJECT_ROLE = ROLE_PREFIX + 'object'
# Spawn above the target so that the ground does not block the spawn; retry much higher if it is occupied.
SPAWN_LIFT = 0.5
SPAWN_RETRY_LIFT = 100.0
SPAWN_RETRY_PERIOD = 1.0
CONFIG_CHECK_PERIOD = 0.5
ROUTE_TOPIC = '/planning/trajectory_generator/neural_network_based_planner/diffusion_planner_node/debug/route_marker'
ROUTE_MAX_LIFE_TIME = 2.0
PUBLISHER_CHECK_DELAY = 5.0
# Walkers have their origin in the middle of the body; used until the actor reports its bounding box.
WALKER_HALF_HEIGHT = 0.9
BBOX_TRIES = 10

TRAIL_STEP = 0.5
TRAJECTORY_LIFT = 0.2
STOP_SPEED = 0.01
MIN_SIZE = 0.1


def _color(rgb, scale=1.0):
    return carla.Color(r=int(rgb[0] * scale), g=int(rgb[1] * scale), b=int(rgb[2] * scale))


def _dash_pieces(start, length, dash, gap):
    """Drawn (begin, end) distances [m] on a segment of the given length that starts at distance start of its
    dashed line (dash on, gap off, repeating from distance 0)."""
    period = dash + gap
    pieces = []
    t = 0.0
    while t < length:
        phase = (start + t) % period
        if phase < dash:
            end = min(length, t + dash - phase)
            pieces.append((t, end))
            t = end
        else:
            t += period - phase
    return pieces


def _dot_positions(start, length, gap):
    """Distances [m] on a segment that starts at distance start of its dotted line: a dot every gap."""
    first = math.ceil(start / gap - 1e-9) * gap - start
    return [first + i * gap for i in range(int(max(0.0, length - first) // gap) + 1) if first + i * gap < length]


def _lerp(begin, end, ratio):
    return carla.Location(x=begin.x + (end.x - begin.x) * ratio, y=begin.y + (end.y - begin.y) * ratio,
                          z=begin.z + (end.z - begin.z) * ratio)


def _blend(a, b, ratio):
    return tuple(int(round(x + (y - x) * ratio)) for x, y in zip(a, b))


def _speed_color(speed_kmh, max_kmh, style):
    """color_min (0) -> color_mid (max_kmh / 2) -> color_max (max_kmh and above), as the Autoware RViz path."""
    ratio = min(1.0, max(0.0, speed_kmh / max_kmh)) if max_kmh > 0.0 else 1.0
    if ratio <= 0.5:
        return _blend(style['color_min'], style['color_mid'], 2.0 * ratio)
    return _blend(style['color_mid'], style['color_max'], 2.0 * ratio - 1.0)


def _spawn_attributes(model):
    return model['blueprint'], model.get('color')


def _object_label(classification):
    if not classification:
        return 'unknown'
    return label_name(int(max(classification, key=lambda c: c.probability).label))


def _object_size(shape):
    """(length, width, height) [m] of an autoware_perception_msgs/Shape."""
    length, width, height = shape.dimensions.x, shape.dimensions.y, shape.dimensions.z
    if shape.type == Shape.CYLINDER:
        width = length if width <= 0.0 else width
    elif shape.type == Shape.POLYGON and shape.footprint.points:
        xs = [p.x for p in shape.footprint.points]
        ys = [p.y for p in shape.footprint.points]
        length, width = max(xs) - min(xs), max(ys) - min(ys)
    return max(MIN_SIZE, length), max(MIN_SIZE, width), max(MIN_SIZE, height)


class AutowareDisplay(Node):

    def __init__(self):
        super().__init__('autoware_display')
        dynamic = ParameterDescriptor(dynamic_typing=True)
        for name, default in (('host', 'localhost'), ('port', 2000), ('timeout', 10.0),
                              ('pose_topic', '/localization/kinematic_state'),
                              ('objects_topic', '/perception/object_recognition/tracking/objects'),
                              ('trajectory_topic', '/planning/trajectory'),
                              ('route_topic', ROUTE_TOPIC), ('route_namespaces', 'lane_lb, lane_rb'),
                              ('display_config_file', 'autoware/autoware_display.yaml'),
                              ('map_frame', 'osm'), ('map_projector_info', ''),
                              ('mode.subscribe.autoware.map_projector_info',
                               'osm/kiapi_260107/map_projector_info.yaml'),
                              ('grid_convergence', True), ('utm_origin', ''), ('z_offset', 0.0),
                              ('max_rate_hz', 20.0), ('objects_rate_hz', 10.0), ('trajectory_rate_hz', 5.0),
                              ('route_rate_hz', 5.0),
                              ('debug_life_time', 0.25), ('stale_timeout', 2.0), ('object_stale_timeout', 0.5),
                              ('max_object_actors', 50), ('trail_life_time', 30.0),
                              ('trajectory_resolution', 0.5), ('trajectory_max_length', 150.0),
                              ('trajectory_max_speed', 10.8), ('trajectory_label_interval', 10.0),
                              ('camera_mode', 'none'), ('camera_view', 'chase'),
                              ('chase_distance', 8.0), ('chase_height', 3.0), ('chase_pitch', -15.0),
                              ('top_height', 50.0), ('top_follow_yaw', False), ('view_yaw_offset', 0.0)):
            self.declare_parameter(name, default, dynamic)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.host = str(self._get('host'))
        self.port = int(self._get('port'))
        self.timeout = float(self._get('timeout'))
        self.z_offset = float(self._get('z_offset'))
        self.life_time = float(self._get('debug_life_time'))
        self.stale_timeout = float(self._get('stale_timeout'))
        self.object_stale_timeout = float(self._get('object_stale_timeout'))
        self.max_object_actors = int(self._get('max_object_actors'))
        self.trail_life_time = float(self._get('trail_life_time'))
        self.periods = {name: (1.0 / rate if rate > 0.0 else 0.0) for name, rate in (
            ('pose', float(self._get('max_rate_hz'))), ('objects', float(self._get('objects_rate_hz'))),
            ('trajectory', float(self._get('trajectory_rate_hz'))), ('route', float(self._get('route_rate_hz'))))}
        self.trajectory_life_time = max(self.life_time, 1.25 * self.periods['trajectory'])
        self.trajectory_resolution = float(self._get('trajectory_resolution'))
        self.trajectory_max_length = float(self._get('trajectory_max_length'))
        self.trajectory_max_speed = float(self._get('trajectory_max_speed'))
        self.trajectory_label_interval = float(self._get('trajectory_label_interval'))
        self.route_namespaces = {ns for ns in str(self._get('route_namespaces')).replace(',', ' ').split()}
        # monotonic time of the last drawn route message, for the life time of its lines
        self._route_drawn = None

        self.client = None
        self.world = None
        self.carla_map = None
        self.debug = None
        self.spectator = None
        self.map_to_carla = None
        self.config = None
        self._config_file = None
        self._config_mtime = None
        self.blueprints = None
        self._known_blueprints = set()
        # {'actor_id', 'model', 'spawn_frame'} of the ego actor, None without one
        self.ego = None
        # (transform, last_seen, speed [km/h]) of the latest ego pose, also when the ego actor is off
        self.ego_pose = None
        self._ego_retry = 0.0
        self._trail_point = None
        # length [m] of the drawn trail, phase of its dashes / dots
        self._trail_length = 0.0
        # object_id hex -> {'actor_id', 'blueprint', 'bbox', 'last_seen', 'spawn_frame'}
        self.objects = {}
        self._object_retry = 0.0
        self._last = {'pose': 0.0, 'objects': 0.0, 'trajectory': 0.0, 'route': 0.0}
        self._frame_warned = set()
        # parameter name -> subscribed topic, checked for publishers PUBLISHER_CHECK_DELAY after setup
        self._topics = {}
        self._publisher_check = time.monotonic() + PUBLISHER_CHECK_DELAY
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    def _get(self, name):
        return self.get_parameter(name).value

    def _on_set_parameters(self, params):
        for param in params:
            if param.name == 'camera_mode':
                mode = str(param.value).strip().lower()
                if mode not in CAMERA_MODES:
                    return SetParametersResult(successful=False,
                                               reason='camera_mode must be one of {}'.format(', '.join(CAMERA_MODES)))
                if mode == 'ego':
                    self._warn_spectator_owner()
            elif param.name == 'camera_view' and str(param.value).strip().lower() not in CAMERA_VIEWS:
                return SetParametersResult(successful=False,
                                           reason='camera_view must be one of {}'.format(', '.join(CAMERA_VIEWS)))
            else:
                error = view_param_error(param.name, param.value)
                if error:
                    return SetParametersResult(successful=False, reason=error)
        return SetParametersResult(successful=True)

    def _warn_spectator_owner(self):
        self.get_logger().warn('the camera moves the server spectator: do not run the bridge tracking camera or the '
                               'teleop display camera at the same time, otherwise they overwrite each other')

    def _share_path(self, name, what):
        path = os.path.expanduser(str(self._get(name)))
        if not os.path.isabs(path):
            path = os.path.join(get_package_share_directory('kiapi_carla_bridge'), 'config', path)
        if not os.path.isfile(path):
            raise ValueError("{} '{}' not found".format(what, path))
        return path

    # ------------------------------------------------------------------ setup

    def setup(self):
        log = self.get_logger()
        mode = str(self._get('camera_mode')).strip().lower()
        if mode not in CAMERA_MODES:
            raise ValueError('camera_mode must be one of {}, got {}'.format(', '.join(CAMERA_MODES), mode))
        if str(self._get('camera_view')).strip().lower() not in CAMERA_VIEWS:
            raise ValueError('camera_view must be one of {}'.format(', '.join(CAMERA_VIEWS)))
        for name in VIEW_NUMBERS:
            error = view_param_error(name, self._get(name))
            if error:
                raise ValueError(error)
        map_frame = str(self._get('map_frame')).strip().lower()
        if map_frame not in MAP_FRAMES:
            raise ValueError('map_frame must be one of {}, got {}'.format(', '.join(MAP_FRAMES), map_frame))

        self._config_file = self._share_path('display_config_file', 'display_config_file')
        self._config_mtime = os.path.getmtime(self._config_file)
        self.config = AutowareDisplayConfig.load(self._config_file)
        log.info('display config {}'.format(self._config_file))

        log.info('connecting to CARLA at {}:{}'.format(self.host, self.port))
        self.client = carla.Client(self.host, self.port)
        self.client.set_timeout(self.timeout)
        from kiapi_carla_bridge.carla_010.client_compat import is_ue5_client, ue5_client_error
        client_version = self.client.get_client_version()
        if not is_ue5_client(client_version):
            raise RuntimeError(ue5_client_error(client_version))
        self._load_world(self.client.get_world())

        self._known_blueprints = {bp.id for bp in self.blueprints.filter('vehicle.*')} | \
                                 {bp.id for bp in self.blueprints.filter('walker.*')}
        self.config.drop_unknown_blueprints(self._known_blueprints)
        for warning in self.config.warnings:
            log.warn(warning)
        for line in self.config.summary():
            log.info(line)
        self._destroy_leftovers()

        if mode == 'ego':
            self._warn_spectator_owner()
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1)
        topics = (('pose_topic', Odometry, self._on_pose), ('objects_topic', TrackedObjects, self._on_objects),
                  ('trajectory_topic', Trajectory, self._on_trajectory), ('route_topic', MarkerArray, self._on_route))
        for name, msg_type, callback in topics:
            value = self._get(name)
            # Launch parses 'off' / 'false' into a bool.
            topic = '' if isinstance(value, bool) else str(value).strip()
            if topic.lower() not in ('', 'none', 'off', 'false'):
                self.create_subscription(msg_type, topic, callback, qos)
                self._topics[name] = topic
                log.info('{}: {}'.format(name, topic))
            else:
                log.info('{}: off'.format(name))
        self.create_timer(CONFIG_CHECK_PERIOD, self._on_timer)
        log.info('displaying Autoware in CARLA, camera_mode {}'.format(mode))

    def _map_to_carla(self):
        frame = str(self._get('map_frame')).strip().lower()
        if frame == 'carla':
            return MapToCarla(frame)
        # The launch argument, else the bridge config of the same vehicle.
        name = 'map_projector_info' if str(self._get('map_projector_info') or '').strip() else \
            'mode.subscribe.autoware.map_projector_info'
        projector = load_map_projector_info(self._share_path(name, name)) if frame == 'osm' else UtmProjector()
        origin = str(self._get('utm_origin') or '').replace(',', ' ').split()
        if origin:
            if len(origin) != 2:
                raise ValueError("utm_origin must be 'easting, northing', got '{}'".format(self._get('utm_origin')))
            utm_to_carla = UtmToCarla((float(origin[0]), float(origin[1]), 0.0), epsg=projector.epsg)
        else:
            try:
                utm_to_carla = load_opendrive_georeference(self.carla_map.to_opendrive()).utm_to_carla(projector.epsg)
            except ValueError as e:
                raise ValueError('map {}: {}; set utm_origin to the CARLA origin in UTM, or map_frame carla'.format(
                    self.carla_map.name, e))
        return MapToCarla(frame, utm_to_carla, projector, bool(self._get('grid_convergence')))

    def _load_world(self, world):
        self.world = world
        self.carla_map = world.get_map()
        self.debug = world.debug
        self.spectator = world.get_spectator()
        self.blueprints = world.get_blueprint_library()
        self.ego = None
        self.objects = {}
        self._trail_point = None
        self.map_to_carla = self._map_to_carla()
        self.get_logger().info('map {}: {}'.format(self.carla_map.name.split('/')[-1], self.map_to_carla.description))

    def _destroy_leftovers(self):
        """Actors of an earlier run that did not shut down cleanly."""
        actors = self.world.get_actors()
        ids = [a.id for pattern in ('vehicle.*', 'walker.*') for a in actors.filter(pattern)
               if a.attributes.get('role_name', '').startswith(ROLE_PREFIX)]
        if ids:
            self.get_logger().warn('destroying {} Autoware display actors left on the server'.format(len(ids)))
            self.client.apply_batch_sync([DestroyActor(i) for i in ids], False)

    def start(self):
        self._thread = threading.Thread(target=self._camera_loop, daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ helpers

    def _due(self, name, now):
        if now - self._last[name] < self.periods[name]:
            return False
        self._last[name] = now
        return True

    def _in_map_frame(self, header, what):
        if header.frame_id == MAP_FRAME_ID:
            return True
        if what not in self._frame_warned:
            self._frame_warned.add(what)
            self.get_logger().warn("{}: frame_id '{}' is not '{}', ignored".format(what, header.frame_id, MAP_FRAME_ID))
        return False

    def _draw_segment(self, begin, end, start, style, color, life_time):
        """Segment begin -> end at distance start [m] of its line, in the line style; returns the distance at end."""
        length = begin.distance(end)
        if style['line'] == 'solid' or length <= 0.0:
            self.debug.draw_line(begin, end, style['thickness'], color, life_time)
        elif style['line'] == 'dashed':
            for a, b in _dash_pieces(start, length, style['dash'], style['gap']):
                self.debug.draw_line(_lerp(begin, end, a / length), _lerp(begin, end, b / length),
                                     style['thickness'], color, life_time)
        else:
            for a in _dot_positions(start, length, style['gap']):
                self.debug.draw_point(_lerp(begin, end, a / length), style['thickness'], color, life_time)
        return start + length

    def _ground_z(self, x, y):
        waypoint = self.carla_map.get_waypoint(carla.Location(x=x, y=y, z=0.0), project_to_road=True,
                                               lane_type=carla.LaneType.Any)
        return (waypoint.transform.location.z if waypoint is not None else 0.0) + self.z_offset

    def _spawn(self, requests):
        """requests: [(key, blueprint, transform)] -> {key: actor_id} of the spawned ones (physics off)."""
        spawned = {}
        pending = list(requests)
        for lift in (SPAWN_LIFT, SPAWN_RETRY_LIFT):
            batch = []
            for _, blueprint, target in pending:
                spawn = carla.Transform(carla.Location(x=target.location.x, y=target.location.y,
                                                       z=target.location.z + lift), target.rotation)
                batch.append(SpawnActor(blueprint, spawn).then(SetSimulatePhysics(FutureActor, False)))
            failed = []
            for request, response in zip(pending, self.client.apply_batch_sync(batch, False)):
                if response.error:
                    failed.append(request)
                else:
                    spawned[request[0]] = response.actor_id
            pending = failed
            if not pending:
                break
        return spawned

    def _blueprint(self, blueprint_id, role_name, color=None):
        blueprint = self.blueprints.find(blueprint_id)
        if blueprint.has_attribute('role_name'):
            blueprint.set_attribute('role_name', role_name)
        if color and blueprint.has_attribute('color'):
            blueprint.set_attribute('color', str(color))
        if blueprint.has_attribute('is_invincible'):
            blueprint.set_attribute('is_invincible', 'true')
        return blueprint

    def _destroy(self, actor_ids):
        if actor_ids:
            self.client.apply_batch([DestroyActor(i) for i in actor_ids])

    # ------------------------------------------------------------------ ego

    def _on_pose(self, msg):
        now = time.monotonic()
        if not self._in_map_frame(msg.header, 'pose') or not self._due('pose', now):
            return
        try:
            with self._lock:
                self._update_ego(msg, now)
        except RuntimeError as e:
            self.get_logger().error('CARLA error: {}'.format(e), throttle_duration_sec=5.0)

    def _update_ego(self, msg, now):
        pose = msg.pose.pose
        x, y, yaw = self.map_to_carla.pose(pose.position.x, pose.position.y, quaternion_yaw(pose.orientation))
        offset_x = self.config.ego_model['offset_x']
        x += offset_x * math.cos(math.radians(yaw))
        y += offset_x * math.sin(math.radians(yaw))
        transform = carla.Transform(carla.Location(x=x, y=y, z=self._ground_z(x, y)), carla.Rotation(yaw=yaw))
        twist = msg.twist.twist.linear
        speed = math.hypot(twist.x, twist.y) * 3.6
        self.ego_pose = (transform, now, speed)
        self._draw_ego(transform, speed)

        if not self.config.display['ego']:
            return
        if self.ego is None:
            if now < self._ego_retry:
                return
            model = dict(self.config.ego_model)
            spawned = self._spawn([(EGO_ROLE, self._blueprint(model['blueprint'], EGO_ROLE, model.get('color')),
                                    transform)])
            if EGO_ROLE not in spawned:
                self._ego_retry = now + SPAWN_RETRY_PERIOD
                self.get_logger().warn("failed to spawn the ego vehicle '{}', retrying".format(model['blueprint']),
                                       throttle_duration_sec=5.0)
                return
            self.ego = {'actor_id': spawned[EGO_ROLE], 'model': model,
                        'spawn_frame': self.world.get_snapshot().frame}
            self.get_logger().info("ego: spawned '{}' (actor id {})".format(model['blueprint'], spawned[EGO_ROLE]))
        self.client.apply_batch([ApplyTransform(self.ego['actor_id'], transform)])

    def _draw_ego(self, transform, speed):
        display = self.config.display
        style = self.config.style
        loc = transform.location
        if display['ego_label']:
            self.debug.draw_string(carla.Location(x=loc.x, y=loc.y, z=loc.z + 2.8),
                                   'autoware ego  {:.0f} km/h'.format(speed), False, _color(style['text']['color']),
                                   self.life_time)
        if display['ego_heading']:
            heading = style['ego_heading']
            yaw = math.radians(transform.rotation.yaw)
            begin = carla.Location(x=loc.x, y=loc.y, z=loc.z + 2.2)
            end = carla.Location(x=loc.x + heading['length'] * math.cos(yaw),
                                 y=loc.y + heading['length'] * math.sin(yaw), z=begin.z)
            self.debug.draw_arrow(begin, end, heading['thickness'], heading['arrow_size'], _color(heading['color']),
                                  self.life_time)
        if display['ego_trail']:
            point = carla.Location(x=loc.x, y=loc.y, z=loc.z + 0.1)
            if self._trail_point is None:
                self._trail_point = point
                self._trail_length = 0.0
            elif point.distance(self._trail_point) >= TRAIL_STEP:
                # Only the new segment: the older ones stay for trail_life_time.
                trail = style['ego_trail']
                self._trail_length = self._draw_segment(self._trail_point, point, self._trail_length, trail,
                                                        _color(trail['color']), self.trail_life_time)
                self._trail_point = point
        else:
            self._trail_point = None

    # ------------------------------------------------------------------ objects

    def _on_objects(self, msg):
        now = time.monotonic()
        if not self._in_map_frame(msg.header, 'objects') or not self._due('objects', now):
            return
        try:
            with self._lock:
                self._update_objects(msg.objects, now)
        except RuntimeError as e:
            self.get_logger().error('CARLA error: {}'.format(e), throttle_duration_sec=5.0)

    def _update_objects(self, objects, now):
        display = self.config.display
        targets = {}
        for obj in objects:
            key = bytes(obj.object_id.uuid).hex()
            label = _object_label(obj.classification)
            kinematics = obj.kinematics
            pose = kinematics.pose_with_covariance.pose
            x, y, yaw = self.map_to_carla.pose(pose.position.x, pose.position.y, quaternion_yaw(pose.orientation))
            size = _object_size(obj.shape)
            ground = self._ground_z(x, y)
            twist = kinematics.twist_with_covariance.twist.linear
            speed = math.hypot(twist.x, twist.y) * 3.6
            self._draw_object(key, label, x, y, ground, yaw, size, speed, kinematics)
            blueprint = self.config.object_models[label] if display['object_actors'] else None
            if blueprint is not None:
                targets[key] = (blueprint, x, y, ground, yaw)

        commands = []
        respawn = [key for key, (blueprint, *_) in targets.items()
                   if key in self.objects and self.objects[key]['blueprint'] != blueprint]
        self._destroy_objects(respawn)
        new = []
        for key, (blueprint, x, y, ground, yaw) in targets.items():
            entry = self.objects.get(key)
            if entry is None:
                new.append(key)
                continue
            entry['last_seen'] = now
            commands.append(ApplyTransform(entry['actor_id'], self._object_transform(entry, x, y, ground, yaw)))
        if commands:
            self.client.apply_batch(commands)

        room = self.max_object_actors - len(self.objects)
        if new and room < len(new):
            self.get_logger().warn('{} objects without actors: max_object_actors {} reached'.format(
                len(new) - max(0, room), self.max_object_actors), throttle_duration_sec=10.0)
        new = new[:max(0, room)]
        if new and now >= self._object_retry:
            self._spawn_objects(new, targets, now)

    def _spawn_objects(self, keys, targets, now):
        requests = []
        for key in keys:
            blueprint, x, y, ground, yaw = targets[key]
            entry = {'blueprint': blueprint, 'bbox': None}
            requests.append((key, self._blueprint(blueprint, OBJECT_ROLE),
                             self._object_transform(entry, x, y, ground, yaw)))
        spawned = self._spawn(requests)
        frame = self.world.get_snapshot().frame
        for key, actor_id in spawned.items():
            self.objects[key] = {'actor_id': actor_id, 'blueprint': targets[key][0], 'bbox': None, 'bbox_tries': 0,
                                 'last_seen': now, 'spawn_frame': frame}
        if len(spawned) < len(keys):
            self._object_retry = now + SPAWN_RETRY_PERIOD
            self.get_logger().warn('failed to spawn {} object actors, retrying'.format(len(keys) - len(spawned)),
                                   throttle_duration_sec=5.0)

    def _object_transform(self, entry, x, y, ground, yaw):
        """Actor transform that puts the actor bounding box center at (x, y) and its bottom on the ground."""
        bbox = entry['bbox']
        if bbox is None and entry.get('bbox_tries', BBOX_TRIES) < BBOX_TRIES:
            entry['bbox_tries'] += 1
            actor = self.world.get_actor(entry['actor_id'])
            if actor is not None and actor.bounding_box.extent.z > 0.0:
                box = actor.bounding_box
                bbox = entry['bbox'] = (box.location.x, box.location.y, box.location.z, box.extent.z)
        if bbox is None:
            walker = entry['blueprint'].startswith('walker.')
            bbox = (0.0, 0.0, 0.0, WALKER_HALF_HEIGHT) if walker else (0.0, 0.0, 0.0, 0.0)
        bx, by, bz, ez = bbox
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        location = carla.Location(x=x - (c * bx - s * by), y=y - (s * bx + c * by), z=ground - bz + ez)
        return carla.Transform(location, carla.Rotation(yaw=yaw))

    def _draw_object(self, key, label, x, y, ground, yaw, size, speed, kinematics):
        display = self.config.display
        if not (display['object_box'] or display['object_arrow'] or display['object_label']):
            return
        style = self.config.style
        length, width, height = size
        rgb = self.config.object_colors[label]
        scale = style['stationary_dim']['factor'] if kinematics.is_stationary and display['stationary_dim'] else 1.0
        center = carla.Location(x=x, y=y, z=ground + height * 0.5)
        if display['object_box']:
            box = carla.BoundingBox(center, carla.Vector3D(x=length * 0.5, y=width * 0.5, z=height * 0.5))
            self.debug.draw_box(box, carla.Rotation(yaw=yaw), style['object_box']['thickness'], _color(rgb, scale),
                                self.life_time)
        top = ground + height + 0.1
        availability = kinematics.orientation_availability
        if display['object_arrow'] and availability != TrackedObjectKinematics.UNAVAILABLE:
            reach = max(0.8, length * 0.7)
            dx, dy = reach * math.cos(math.radians(yaw)), reach * math.sin(math.radians(yaw))
            begin = carla.Location(x=x, y=y, z=top)
            front = carla.Location(x=x + dx, y=y + dy, z=top)
            arrow = style['object_arrow']
            if availability == TrackedObjectKinematics.SIGN_UNKNOWN:
                # Axis known, direction not: a line through the object instead of an arrow.
                self.debug.draw_line(carla.Location(x=x - dx, y=y - dy, z=top), front, arrow['thickness'],
                                     _color(rgb, scale), self.life_time)
            else:
                self.debug.draw_arrow(begin, front, arrow['thickness'], arrow['arrow_size'], _color(rgb, scale),
                                      self.life_time)
        if display['object_label']:
            text = '{} {}  {:.0f} km/h{}'.format(label, key[:4], speed, '  stopped' if kinematics.is_stationary else '')
            self.debug.draw_string(carla.Location(x=x, y=y, z=top + 0.3), text, False, _color(style['text']['color']),
                                   self.life_time)

    def _destroy_objects(self, keys):
        self._destroy([self.objects[key]['actor_id'] for key in keys])
        for key in keys:
            del self.objects[key]

    # ------------------------------------------------------------------ trajectory

    def _on_trajectory(self, msg):
        now = time.monotonic()
        if not self.config.display['trajectory'] or not self._in_map_frame(msg.header, 'trajectory') \
                or not self._due('trajectory', now):
            return
        try:
            with self._lock:
                self._draw_trajectory(msg.points)
        except RuntimeError as e:
            self.get_logger().error('CARLA error: {}'.format(e), throttle_duration_sec=5.0)

    def _draw_trajectory(self, points):
        display = self.config.display
        style = self.config.style
        life_time = self.trajectory_life_time
        half_width = self.config.ego_model['width'] * 0.5
        kept = []
        stop = None
        length = 0.0
        previous = None
        next_label = 0.0
        for point in points:
            pose = point.pose
            if previous is not None:
                length += math.hypot(pose.position.x - previous.x, pose.position.y - previous.y)
                if length > self.trajectory_max_length:
                    break
            previous = pose.position
            speed = abs(point.longitudinal_velocity_mps) * 3.6
            is_stop = stop is None and speed < STOP_SPEED * 3.6
            if kept and not is_stop and length - kept[-1][0] < self.trajectory_resolution:
                continue
            x, y, yaw = self.map_to_carla.pose(pose.position.x, pose.position.y, quaternion_yaw(pose.orientation))
            location = carla.Location(x=x, y=y, z=self._ground_z(x, y) + TRAJECTORY_LIFT)
            kept.append((length, location, yaw, speed))
            if is_stop:
                stop = location
            if display['trajectory_labels'] and length >= next_label:
                self.debug.draw_string(carla.Location(x=x, y=y, z=location.z + 1.0), '{:.0f}'.format(speed), False,
                                       _color(style['text']['color']), life_time)
                next_label = length + max(self.trajectory_label_interval, self.trajectory_resolution)

        line, bounds = style['trajectory'], style['trajectory_bounds']
        # distance [m] along the center line and along each bound, phase of their dashes / dots
        drawn = {0.0: 0.0, -1.0: 0.0, 1.0: 0.0}
        for (_, begin, begin_yaw, speed), (_, end, end_yaw, _) in zip(kept, kept[1:]):
            rgb = _speed_color(speed, self.trajectory_max_speed, line) if display['trajectory_velocity_color'] \
                else line['color']
            drawn[0.0] = self._draw_segment(begin, end, drawn[0.0], line, _color(rgb), life_time)
            if display['trajectory_bounds']:
                for side in (-1.0, 1.0):
                    drawn[side] = self._draw_segment(
                        self._side(begin, begin_yaw, side * half_width), self._side(end, end_yaw, side * half_width),
                        drawn[side], bounds, _color(bounds['color']), life_time)
        if stop is not None and display['trajectory_stop_point']:
            mark = style['trajectory_stop_point']
            self.debug.draw_line(stop, carla.Location(x=stop.x, y=stop.y, z=stop.z + mark['height']),
                                 mark['thickness'], _color(mark['color']), life_time)

    # ------------------------------------------------------------------ route

    def _on_route(self, msg):
        """Lane bounds of the route (LINE_STRIP markers of route_namespaces, e.g. the diffusion planner route)."""
        now = time.monotonic()
        if not self.config.display['route_bounds'] or not self._due('route', now):
            return
        strips = [m for m in msg.markers if m.ns in self.route_namespaces and m.type == Marker.LINE_STRIP and
                  m.action == Marker.ADD and len(m.points) > 1]
        if not strips or not self._in_map_frame(strips[0].header, 'route'):
            return
        # Until the next message, which comes at the planner rate (diffusion planner about 3 Hz).
        interval = now - self._route_drawn if self._route_drawn is not None else self.periods['route']
        self._route_drawn = now
        life_time = min(ROUTE_MAX_LIFE_TIME, max(self.life_time, 1.25 * interval))
        try:
            with self._lock:
                self._draw_route(strips, life_time)
        except RuntimeError as e:
            self.get_logger().error('CARLA error: {}'.format(e), throttle_duration_sec=5.0)

    def _draw_route(self, strips, life_time):
        style = self.config.style['route_bounds']
        color = _color(style['color'])
        for marker in strips:
            previous = None
            drawn = 0.0
            for point in marker.points:
                x, y = self.map_to_carla.point(point.x, point.y)
                location = carla.Location(x=x, y=y, z=self._ground_z(x, y) + TRAJECTORY_LIFT)
                if previous is not None:
                    drawn = self._draw_segment(previous, location, drawn, style, color, life_time)
                previous = location

    @staticmethod
    def _side(location, yaw, offset):
        """location shifted by offset [m] sideways (positive: right in CARLA)."""
        yaw = math.radians(yaw)
        return carla.Location(x=location.x - offset * math.sin(yaw), y=location.y + offset * math.cos(yaw),
                              z=location.z)

    # ------------------------------------------------------------------ cleanup

    def _on_timer(self):
        if self._publisher_check is not None and time.monotonic() >= self._publisher_check:
            self._publisher_check = None
            for name, topic in self._topics.items():
                if self.count_publishers(topic) == 0:
                    self.get_logger().warn('{}: no publisher on {} (check the topic name, ROS_DOMAIN_ID and RMW, or '
                                           'set {}:=<topic>)'.format(name, topic, name))
        try:
            with self._lock:
                self._reload_config_if_changed()
                self._remove_stale(time.monotonic())
                self._forget_vanished()
        except RuntimeError as e:
            self.get_logger().error('CARLA error: {}'.format(e), throttle_duration_sec=5.0)

    def _reload_config_if_changed(self):
        log = self.get_logger()
        try:
            mtime = os.path.getmtime(self._config_file)
        except OSError as e:
            log.warn('display config: {}'.format(e), throttle_duration_sec=10.0)
            return
        if mtime == self._config_mtime:
            return
        self._config_mtime = mtime
        try:
            config = AutowareDisplayConfig.load(self._config_file)
            config.drop_unknown_blueprints(self._known_blueprints)
        except (OSError, ValueError, yaml.YAMLError) as e:
            log.error('display config {} not applied, keeping the previous one: {}'.format(self._config_file, e))
            return
        for warning in config.warnings:
            log.warn(warning)
        self.config = config
        log.info('display config reloaded: {}'.format(config.display_text()))

        if self.ego is not None and (not config.display['ego'] or
                                     _spawn_attributes(self.ego['model']) != _spawn_attributes(config.ego_model)):
            self._destroy_ego()
            if config.display['ego']:
                log.info('ego: model changed, respawning')
        # Changed object models respawn with the next message.
        if not config.display['object_actors']:
            self._destroy_objects(list(self.objects))

    def _destroy_ego(self):
        if self.ego is not None:
            self._destroy([self.ego['actor_id']])
            self.ego = None

    def _forget_vanished(self):
        """Actors destroyed by another client are spawned again with the next message."""
        if self.ego is None and not self.objects:
            return
        # get_actors() answers from the client cache, which keeps the actors this client spawned; the tick
        # snapshot lists the living ones, but only those spawned before that tick
        snapshot = self.world.get_snapshot()

        def vanished(entry):
            return snapshot.frame > entry['spawn_frame'] + 1 and snapshot.find(entry['actor_id']) is None

        if self.ego is not None and vanished(self.ego):
            self.ego = None
            self.get_logger().warn('ego: actor was destroyed by another client, respawning')
        gone = [key for key, entry in self.objects.items() if vanished(entry)]
        for key in gone:
            del self.objects[key]

    def _remove_stale(self, now):
        if self.ego_pose is not None and now - self.ego_pose[1] > self.stale_timeout:
            self.ego_pose = None
            self._trail_point = None
            if self.ego is not None:
                self._destroy_ego()
                self.get_logger().info('ego: no pose for {}s, destroyed'.format(self.stale_timeout))
        stale = [key for key, entry in self.objects.items() if now - entry['last_seen'] > self.object_stale_timeout]
        self._destroy_objects(stale)

    def destroy_display(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(3.0)
        with self._lock:
            if self.client is None:
                return
            ids = [entry['actor_id'] for entry in self.objects.values()]
            if self.ego is not None:
                ids.append(self.ego['actor_id'])
            if not ids:
                return
            try:
                self.client.apply_batch_sync([DestroyActor(i) for i in ids], False)
                self.get_logger().info('destroyed {} Autoware display actors'.format(len(ids)))
            except RuntimeError as e:
                self.get_logger().error('failed to destroy the Autoware display actors: {}'.format(e))
            self.ego = None
            self.objects = {}

    # ------------------------------------------------------------------ camera

    def _camera_loop(self):
        log = self.get_logger()
        while not self._stop.is_set() and rclpy.ok():
            try:
                snapshot = self.world.wait_for_tick(2.0)
            except RuntimeError:
                log.warn('no tick from the CARLA server (synchronous mode without a ticking client?)',
                         throttle_duration_sec=10.0)
                continue
            try:
                with self._lock:
                    if snapshot.id != self.world.id:
                        # A map (re)load starts a new episode: old actors and spectator are gone.
                        log.info('map changed, switching to the new world')
                        self._load_world(self.client.get_world())
                        continue
                    self._update_camera(snapshot)
            except (RuntimeError, ValueError) as e:
                log.error('camera: {}'.format(e), throttle_duration_sec=5.0)

    def _update_camera(self, snapshot):
        if str(self._get('camera_mode')).strip().lower() != 'ego':
            return
        actor = snapshot.find(self.ego['actor_id']) if self.ego is not None else None
        if actor is not None:
            ego_tf = actor.get_transform()
        elif self.ego_pose is not None:
            ego_tf = self.ego_pose[0]
        else:
            self.get_logger().warn('camera: no ego pose on {} (yet)'.format(self._get('pose_topic')),
                                   throttle_duration_sec=5.0)
            return
        self.spectator.set_transform(camera_transform(
            ego_tf, self._get('camera_view'), self._get('chase_distance'), self._get('chase_height'),
            self._get('chase_pitch'), self._get('top_height'), self._get('top_follow_yaw'),
            self._get('view_yaw_offset')))


def main(args=None):
    rclpy.init(args=args)
    node = AutowareDisplay()
    try:
        node.setup()
        node.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:  # pylint: disable=broad-except
        node.get_logger().fatal('{}'.format(e))
    finally:
        # Ctrl+C under ros2 launch delivers SIGINT twice (terminal and launch); a second
        # KeyboardInterrupt here would leave the actors on the server.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_display()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
