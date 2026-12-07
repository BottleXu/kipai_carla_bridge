"""
Teleoperation display for kiapi_carla_bridge (CARLA 0.10.0).

Shows the server view of /server/display_out (display_info_msgs/DisplayInfoTransmit) in CARLA:
  vehicles:  one actor per vehicle_id (role_name teleop_vehicle_<id>), model from the display config,
             physics off, moved with every message
  obstacles: debug boxes, heading arrows and labels; detections of the vehicles colored by risk level
             (0 green, 1 yellow, else red), detections of the infras gray; optional physics-off actors
             from object_models (car: closest size among the list) with a random recommended color
  spectator: camera_mode vehicle follows a vehicle_id, infra sits at an infra_id (pose from the display
             config), none and manual leave it alone (manual: moved by the carla_gui buttons)
Each item can be switched off in the display section of the display config, which is reread when it changes.

It never ticks the world, so it runs next to the bridge that does. The camera follows the server ticks
(wait_for_tick) like carla_simple_tracking_camera_010; do not run both on the same server.

display_info_msgs units: positions UTM52N [cm], heading [0.01 deg] compass (north 0, clockwise),
sizes [mm], linear velocity [cm/s], vehicle velocity [km/h].
Object type: 0=unknown, 1=car, 2=truck, 3=bus, 4=pedestrian, 5=bicycle; 6-255 treated as unknown.

Camera parameters can be changed at runtime, e.g.
  ros2 param set /teleoperation/teleop_display camera_mode infra
  ros2 param set /teleoperation/teleop_display camera_target_id 1
"""

import math
import os
import random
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

from display_info_msgs.msg import DisplayInfoTransmit

from kiapi_carla_bridge.carla_010.bridge.tracking_camera import camera_transform
from kiapi_carla_bridge.carla_010.bridge.view_params import VIEW_NUMBERS, view_param_error
from kiapi_carla_bridge.carla_010.teleoperation.display_config import (
    MAX_ID, DisplayConfig, object_type_name)
from kiapi_carla_bridge.geo import UtmToCarla, load_opendrive_georeference

SpawnActor = carla.command.SpawnActor
SetSimulatePhysics = carla.command.SetSimulatePhysics
ApplyTransform = carla.command.ApplyTransform
DestroyActor = carla.command.DestroyActor
FutureActor = carla.command.FutureActor

CAMERA_MODES = ('none', 'vehicle', 'infra', 'manual')
CAMERA_VIEWS = ('chase', 'top')
ROLE_PREFIX = 'teleop_vehicle_'
OBJECT_ROLE = 'teleop_display_object'
# Spawn above the target so that the ground does not block the spawn; retry much higher if it is occupied.
SPAWN_LIFT = 0.5
SPAWN_RETRY_LIFT = 100.0
SPAWN_RETRY_PERIOD = 1.0
PITCH_LIMIT = 89.9
# Walkers have their origin in the middle of the body; used until the actor reports its bounding box.
WALKER_HALF_HEIGHT = 0.9
BBOX_TRIES = 10

RISK_COLORS = {0: (0, 255, 0), 1: (255, 255, 0)}
RISK_COLOR_HIGH = (255, 0, 0)
INFRA_OBJECT_COLOR = (200, 200, 200)
ARROW_COLOR = (255, 128, 0)
HEADING_COLOR = (0, 255, 255)
PATH_COLOR = (255, 255, 0)
RISK_RANGE_COLOR = (0, 128, 255)
INFRA_RANGE_COLOR = (200, 200, 200)
TEXT_COLOR = (255, 255, 255)
# visual_node draws the risk range cylinder with radius risk_range + this [m]
RISK_RANGE_MARGIN = 2.3175
CIRCLE_SEGMENTS = 36
CONFIG_CHECK_PERIOD = 0.5


def _color(rgb):
    return carla.Color(r=rgb[0], g=rgb[1], b=rgb[2])


def _parse_ids(text):
    """'3, 5 7' -> {3, 5, 7}"""
    ids = set()
    for part in str(text or '').replace(',', ' ').split():
        value = int(part)
        if not 0 <= value <= MAX_ID:
            raise ValueError('ID {} is out of range 0-{}'.format(value, MAX_ID))
        ids.add(value)
    return ids


class TeleopDisplay(Node):

    def __init__(self):
        super().__init__('teleop_display')
        dynamic = ParameterDescriptor(dynamic_typing=True)
        for name, default in (('host', 'localhost'), ('port', 2000), ('timeout', 10.0),
                              ('input_topic', '/server/display_out'),
                              ('display_config_file', 'teleoperation/teleop_display.yaml'),
                              ('max_rate_hz', 10.0), ('utm_origin', ''), ('heading_offset_deg', 0.0),
                              ('z_offset', 0.0), ('exclude_vehicle_ids', ''), ('debug_life_time', 0.2),
                              ('stale_timeout', 2.0), ('max_object_actors', 80),
                              ('camera_mode', 'none'), ('camera_target_id', 0), ('camera_view', 'chase'),
                              ('chase_distance', 8.0), ('chase_height', 3.0), ('chase_pitch', -15.0),
                              ('top_height', 50.0), ('top_follow_yaw', False), ('view_yaw_offset', 0.0)):
            self.declare_parameter(name, default, dynamic)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.host = str(self._get('host'))
        self.port = int(self._get('port'))
        self.timeout = float(self._get('timeout'))
        self.max_rate_hz = float(self._get('max_rate_hz'))
        self.heading_offset_deg = float(self._get('heading_offset_deg'))
        self.z_offset = float(self._get('z_offset'))
        self.exclude_ids = _parse_ids(self._get('exclude_vehicle_ids'))
        self.life_time = float(self._get('debug_life_time'))
        self.stale_timeout = float(self._get('stale_timeout'))
        self.max_object_actors = int(self._get('max_object_actors'))

        self.client = None
        self.world = None
        self.carla_map = None
        self.debug = None
        self.spectator = None
        self.utm_to_carla = None
        self.config = None
        self._config_file = None
        self._config_mtime = None
        self.blueprints = None
        self._known_blueprints = set()
        # blueprint id -> (length, width, height) [m] from the blueprint bounding box
        self._blueprint_sizes = {}
        # vehicle_id -> {'actor_id', 'model', 'last_seen', 'spawn_frame'}
        self.vehicles = {}
        # object key -> {'actor_id', 'blueprint', 'bbox', 'bbox_tries', 'last_seen', 'spawn_frame'}
        self.objects = {}
        self._object_retry = 0.0
        # vehicle_id -> (transform, last_seen): latest pose, also when vehicle actors are off
        self.poses = {}
        # infra_id -> (x, y, ground z, detection_scope [m])
        self.infras = {}
        self._lock = threading.Lock()
        self._last_process = 0.0
        self._camera_key = None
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
                if mode in ('vehicle', 'infra'):
                    self._warn_spectator_owner()
            elif param.name == 'camera_view' and str(param.value).strip().lower() not in CAMERA_VIEWS:
                return SetParametersResult(successful=False,
                                           reason='camera_view must be one of {}'.format(', '.join(CAMERA_VIEWS)))
            elif param.name == 'camera_target_id':
                try:
                    target = int(param.value)
                except (TypeError, ValueError):
                    return SetParametersResult(successful=False, reason='camera_target_id must be an integer')
                if not 0 <= target <= MAX_ID:
                    return SetParametersResult(successful=False,
                                               reason='camera_target_id must be 0-{}'.format(MAX_ID))
            else:
                error = view_param_error(param.name, param.value)
                if error:
                    return SetParametersResult(successful=False, reason=error)
        self._camera_key = None
        return SetParametersResult(successful=True)

    def _warn_spectator_owner(self):
        self.get_logger().warn('the camera moves the server spectator: turn off the bridge tracking camera '
                               '(tracking_camera:=false), otherwise both overwrite each other')

    def _config_path(self):
        path = os.path.expanduser(str(self._get('display_config_file')))
        if not os.path.isabs(path):
            path = os.path.join(get_package_share_directory('kiapi_carla_bridge'), 'config', path)
        if not os.path.isfile(path):
            raise ValueError("display_config_file '{}' not found".format(path))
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

        self._config_file = self._config_path()
        self._config_mtime = os.path.getmtime(self._config_file)
        self.config = DisplayConfig.load(self._config_file)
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
        if self.config.default_model['blueprint'] not in self._known_blueprints:
            raise ValueError("default vehicle model '{}' is not on the server".format(
                self.config.default_model['blueprint']))
        self.config.drop_unknown_blueprints(self._known_blueprints)
        self._cache_blueprint_sizes()
        for warning in self.config.warnings:
            log.warn(warning)
        for line in self.config.summary():
            log.info(line)
        if self.exclude_ids:
            log.info('excluded vehicle IDs: {}'.format(sorted(self.exclude_ids)))
        self._destroy_leftovers()

        if mode in ('vehicle', 'infra'):
            self._warn_spectator_owner()
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1)
        topic = str(self._get('input_topic'))
        self.create_subscription(DisplayInfoTransmit, topic, self._on_display, qos)
        self.create_timer(CONFIG_CHECK_PERIOD, self._on_timer)
        log.info('displaying {} in CARLA, camera_mode {}'.format(topic, mode))

    def _load_world(self, world):
        log = self.get_logger()
        self.world = world
        self.carla_map = world.get_map()
        self.debug = world.debug
        self.spectator = world.get_spectator()
        self.blueprints = world.get_blueprint_library()
        self.vehicles = {}
        self.objects = {}
        self.poses = {}
        self._camera_key = None
        self._blueprint_sizes = {}

        origin = str(self._get('utm_origin') or '').replace(',', ' ').split()
        if origin:
            if len(origin) != 2:
                raise ValueError("utm_origin must be 'easting, northing', got '{}'".format(self._get('utm_origin')))
            self.utm_to_carla = UtmToCarla((float(origin[0]), float(origin[1]), 0.0))
        else:
            try:
                self.utm_to_carla = load_opendrive_georeference(self.carla_map.to_opendrive()).utm_to_carla()
            except ValueError as e:
                raise ValueError('map {}: {}; set utm_origin to the CARLA origin in UTM52N'.format(
                    self.carla_map.name, e))
        log.info('map {}: {}'.format(self.carla_map.name.split('/')[-1], self.utm_to_carla.description))

    def _destroy_leftovers(self):
        """Vehicles and object actors of an earlier run that did not shut down cleanly."""
        leftovers = []
        for actor in self.world.get_actors():
            role = actor.attributes.get('role_name', '')
            if role.startswith(ROLE_PREFIX) or role == OBJECT_ROLE:
                leftovers.append(actor.id)
        if leftovers:
            self.get_logger().warn('destroying {} teleop actors left on the server'.format(len(leftovers)))
            self.client.apply_batch_sync([DestroyActor(i) for i in leftovers], False)

    def _cache_blueprint_sizes(self):
        """(length, width, height) [m] of each known blueprint used for car size matching."""
        self._blueprint_sizes = {}
        for blueprint_id in self._known_blueprints:
            try:
                bp = self.blueprints.find(blueprint_id)
            except IndexError:
                continue
            # Blueprint has no bounding box until spawned; use a temporary spawn if needed later.
            # Prefer sizes from already-spawned actors of the same type when available.
            self._blueprint_sizes[blueprint_id] = None
        car_model = self.config.object_models.get('car')
        if isinstance(car_model, list):
            self._measure_car_blueprints(car_model)

    def _measure_car_blueprints(self, blueprint_ids):
        """Spawn candidates briefly (physics off, high above) to read bounding boxes, then destroy them."""
        pending = [bp for bp in blueprint_ids if self._blueprint_sizes.get(bp) is None]
        if not pending:
            return
        lift = SPAWN_RETRY_LIFT
        batch = []
        for blueprint_id in pending:
            blueprint = self._object_blueprint(blueprint_id)
            spawn = carla.Transform(carla.Location(x=0.0, y=0.0, z=lift), carla.Rotation())
            batch.append(SpawnActor(blueprint, spawn).then(SetSimulatePhysics(FutureActor, False)))
        responses = self.client.apply_batch_sync(batch, False)
        actor_ids = []
        for blueprint_id, response in zip(pending, responses):
            if response.error:
                self.get_logger().warn("could not measure car blueprint '{}': {}".format(
                    blueprint_id, response.error))
                continue
            actor = self.world.get_actor(response.actor_id)
            if actor is None:
                continue
            extent = actor.bounding_box.extent
            self._blueprint_sizes[blueprint_id] = (2.0 * extent.x, 2.0 * extent.y, 2.0 * extent.z)
            actor_ids.append(response.actor_id)
        if actor_ids:
            self.client.apply_batch_sync([DestroyActor(i) for i in actor_ids], False)
            self.get_logger().info('measured {} car blueprints for size matching'.format(len(actor_ids)))

    def start(self):
        self._thread = threading.Thread(target=self._camera_loop, daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ conversion

    def _xy(self, position):
        return self.utm_to_carla(position.x * 0.01, position.y * 0.01)

    def _ground_z(self, x, y):
        waypoint = self.carla_map.get_waypoint(carla.Location(x=x, y=y, z=0.0), project_to_road=True,
                                               lane_type=carla.LaneType.Any)
        return (waypoint.transform.location.z if waypoint is not None else 0.0) + self.z_offset

    def _yaw(self, orientation):
        """display_info heading (compass, 0.01 deg) -> CARLA yaw [deg]."""
        return orientation.heading * 0.01 - 90.0 + self.heading_offset_deg

    # ------------------------------------------------------------------ display

    def _on_display(self, msg):
        now = time.monotonic()
        if self.max_rate_hz > 0.0 and now - self._last_process < 1.0 / self.max_rate_hz:
            return
        self._last_process = now
        try:
            with self._lock:
                self._update_infras(msg.display_info.infra)
                self._update_vehicles(msg.display_info.vehicle, now)
                self._update_objects(msg.display_info, now)
                self._remove_stale(now)
        except RuntimeError as e:
            self.get_logger().error('CARLA error: {}'.format(e), throttle_duration_sec=5.0)

    def _update_infras(self, infras):
        display = self.config.display
        for infra in infras:
            infra_id = int(infra.status_bar.infra_id)
            status = infra.infra_display.infra_status
            x, y = self._xy(status.position)
            ground = self._ground_z(x, y)
            scope = float(status.infra_detection_scope)
            self.infras[infra_id] = (x, y, ground, scope)
            if display['infra_label']:
                self.debug.draw_string(carla.Location(x=x, y=y, z=ground + 3.0), 'infra {}'.format(infra_id),
                                       False, _color(TEXT_COLOR), self.life_time)
            if display['infra_range'] and scope > 0.0:
                self._draw_circle(x, y, ground + 0.1, scope * 0.5, INFRA_RANGE_COLOR)

    def _draw_circle(self, x, y, z, radius, rgb):
        color = _color(rgb)
        previous = None
        for i in range(CIRCLE_SEGMENTS + 1):
            angle = 2.0 * math.pi * i / CIRCLE_SEGMENTS
            point = carla.Location(x=x + radius * math.cos(angle), y=y + radius * math.sin(angle), z=z)
            if previous is not None:
                self.debug.draw_line(previous, point, 0.1, color, self.life_time)
            previous = point

    def _vehicle_transform(self, vehicle_id, status):
        x, y = self._xy(status.position)
        yaw = self._yaw(status.orientation)
        entry = self.vehicles.get(vehicle_id)
        offset_x = float((self.config.vehicle_model(vehicle_id) if entry is None else entry['model'])['offset_x'])
        x += offset_x * math.cos(math.radians(yaw))
        y += offset_x * math.sin(math.radians(yaw))
        return carla.Transform(carla.Location(x=x, y=y, z=self._ground_z(x, y)), carla.Rotation(yaw=yaw))

    def _update_vehicles(self, vehicles, now):
        transforms = {}
        for vehicle in vehicles:
            vehicle_id = int(vehicle.vehicle_id)
            if vehicle_id in self.exclude_ids:
                continue
            status = vehicle.vehicle_display.vehicle_status
            transform = self._vehicle_transform(vehicle_id, status)
            transforms[vehicle_id] = transform
            self.poses[vehicle_id] = (transform, now)
            self._draw_vehicle(vehicle, transform)
        if not self.config.display['vehicles']:
            return

        new = [vehicle_id for vehicle_id in transforms if vehicle_id not in self.vehicles]
        if new:
            self._spawn_vehicles(new, transforms)
        commands = []
        for vehicle_id, transform in transforms.items():
            entry = self.vehicles.get(vehicle_id)
            if entry is not None:
                entry['last_seen'] = now
                commands.append(ApplyTransform(entry['actor_id'], transform))
        if commands:
            self.client.apply_batch(commands)

    def _spawn_vehicles(self, vehicle_ids, transforms):
        log = self.get_logger()
        pending = list(vehicle_ids)
        for lift in (SPAWN_LIFT, SPAWN_RETRY_LIFT):
            batch = []
            for vehicle_id in pending:
                model = self.config.vehicle_model(vehicle_id)
                blueprint = self.blueprints.find(model['blueprint'])
                if blueprint.has_attribute('role_name'):
                    blueprint.set_attribute('role_name', '{}{}'.format(ROLE_PREFIX, vehicle_id))
                if model.get('color') and blueprint.has_attribute('color'):
                    blueprint.set_attribute('color', str(model['color']))
                target = transforms[vehicle_id]
                spawn = carla.Transform(carla.Location(x=target.location.x, y=target.location.y,
                                                       z=target.location.z + lift), target.rotation)
                batch.append(SpawnActor(blueprint, spawn).then(SetSimulatePhysics(FutureActor, False)))
            failed = []
            responses = self.client.apply_batch_sync(batch, False)
            spawn_frame = self.world.get_snapshot().frame
            for vehicle_id, response in zip(pending, responses):
                if response.error:
                    failed.append(vehicle_id)
                    continue
                model = self.config.vehicle_model(vehicle_id)
                self.vehicles[vehicle_id] = {'actor_id': response.actor_id, 'model': model, 'last_seen': 0.0,
                                             'spawn_frame': spawn_frame}
                log.info("vehicle {}: spawned '{}' (actor id {})".format(
                    vehicle_id, model['blueprint'], response.actor_id))
            pending = failed
            if not pending:
                return
        log.warn('failed to spawn vehicles {}, retrying with the next message'.format(pending),
                 throttle_duration_sec=5.0)

    def _draw_vehicle(self, vehicle, transform):
        display = self.config.display
        loc = transform.location
        status = vehicle.vehicle_display.vehicle_status
        if display['vehicle_label']:
            self.debug.draw_string(carla.Location(x=loc.x, y=loc.y, z=loc.z + 2.8),
                                   'vehicle {}  {} km/h'.format(vehicle.vehicle_id, vehicle.status_bar.velocity),
                                   False, _color(TEXT_COLOR), self.life_time)
        if display['vehicle_heading']:
            yaw = math.radians(transform.rotation.yaw)
            begin = carla.Location(x=loc.x, y=loc.y, z=loc.z + 2.2)
            end = carla.Location(x=loc.x + 5.0 * math.cos(yaw), y=loc.y + 5.0 * math.sin(yaw), z=begin.z)
            self.debug.draw_arrow(begin, end, 0.15, 0.5, _color(HEADING_COLOR), self.life_time)
        if display['risk_range']:
            self._draw_circle(loc.x, loc.y, loc.z + 0.1, float(status.risk_range) + RISK_RANGE_MARGIN,
                              RISK_RANGE_COLOR)
        if display['vehicle_path']:
            previous = None
            for waypoint in status.waypoints:
                x, y = self._xy(waypoint)
                point = carla.Location(x=x, y=y, z=self._ground_z(x, y) + 0.2)
                if previous is not None:
                    self.debug.draw_line(previous, point, 0.1, _color(PATH_COLOR), self.life_time)
                previous = point

    def _update_objects(self, info, now):
        display = self.config.display
        targets = {}
        if display['vehicle_objects']:
            for vehicle in info.vehicle:
                vehicle_id = int(vehicle.vehicle_id)
                if vehicle_id in self.exclude_ids:
                    continue
                for obj in vehicle.vehicle_display.object:
                    key = 'v{}_{}'.format(vehicle_id, int(obj.id))
                    rgb = RISK_COLORS.get(int(obj.risk_level), RISK_COLOR_HIGH)
                    self._collect_object(key, obj, rgb, targets)
        if display['infra_objects']:
            for infra in info.infra:
                infra_id = int(infra.status_bar.infra_id)
                for obj in infra.infra_display.object:
                    key = 'i{}_{}'.format(infra_id, int(obj.id))
                    self._collect_object(key, obj, INFRA_OBJECT_COLOR, targets)

        if not display['object_actors']:
            if self.objects:
                self._destroy_objects(list(self.objects))
            return

        commands = []
        respawn = [key for key, (blueprint, *_) in targets.items()
                   if key in self.objects and self.objects[key]['blueprint'] != blueprint]
        self._destroy_objects(respawn)
        gone = [key for key in self.objects if key not in targets]
        self._destroy_objects(gone)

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

    def _collect_object(self, key, obj, rgb, targets):
        display = self.config.display
        x, y = self._xy(obj.position)
        yaw = self._yaw(obj.orientation)
        depth, width, height = obj.size.depth / 1000.0, obj.size.width / 1000.0, obj.size.height / 1000.0
        ground = self._ground_z(x, y)
        label = object_type_name(obj.type)
        self._draw_object(obj, x, y, ground, yaw, depth, width, height, rgb, label)
        if not display['object_actors']:
            return
        blueprint = self._select_object_blueprint(label, depth, width, height)
        if blueprint is not None:
            targets[key] = (blueprint, x, y, ground, yaw)

    def _select_object_blueprint(self, label, depth, width, height):
        model = self.config.object_models.get(label)
        if model is None:
            return None
        if not isinstance(model, list):
            return model
        best, best_dist = None, None
        for blueprint_id in model:
            size = self._blueprint_sizes.get(blueprint_id)
            if size is None:
                continue
            bl, bw, bh = size
            dist = (bl - depth) ** 2 + (bw - width) ** 2 + (bh - height) ** 2
            if best_dist is None or dist < best_dist:
                best, best_dist = blueprint_id, dist
        return best or (model[0] if model else None)

    def _draw_object(self, obj, x, y, ground, yaw, depth, width, height, rgb, label):
        display = self.config.display
        if not (display['object_box'] or display['object_arrow'] or display['object_label']):
            return
        center = carla.Location(x=x, y=y, z=ground + height * 0.5)
        if display['object_box']:
            box = carla.BoundingBox(center, carla.Vector3D(x=depth * 0.5, y=width * 0.5, z=height * 0.5))
            self.debug.draw_box(box, carla.Rotation(yaw=yaw), 0.1, _color(rgb), self.life_time)

        top = ground + height + 0.1
        if display['object_arrow']:
            begin = carla.Location(x=x, y=y, z=top)
            length = max(0.8, depth * 0.7)
            end = carla.Location(x=x + length * math.cos(math.radians(yaw)),
                                 y=y + length * math.sin(math.radians(yaw)), z=top)
            self.debug.draw_arrow(begin, end, 0.1, 0.3, _color(ARROW_COLOR), self.life_time)

        if display['object_label']:
            speed = math.hypot(obj.linear_vel.x, obj.linear_vel.y) / 100.0
            self.debug.draw_string(carla.Location(x=x, y=y, z=top + 0.3),
                                   '{} {}  {:.2f} m/s'.format(label, obj.id, speed), False, _color(TEXT_COLOR),
                                   self.life_time)

    def _object_blueprint(self, blueprint_id):
        blueprint = self.blueprints.find(blueprint_id)
        if blueprint.has_attribute('role_name'):
            blueprint.set_attribute('role_name', OBJECT_ROLE)
        if blueprint.has_attribute('color'):
            colors = blueprint.get_attribute('color').recommended_values
            if colors:
                blueprint.set_attribute('color', random.choice(colors))
        if blueprint.has_attribute('is_invincible'):
            blueprint.set_attribute('is_invincible', 'true')
        return blueprint

    def _spawn_objects(self, keys, targets, now):
        pending = []
        for key in keys:
            blueprint, x, y, ground, yaw = targets[key]
            entry = {'blueprint': blueprint, 'bbox': None, 'bbox_tries': 0}
            pending.append((key, self._object_blueprint(blueprint),
                            self._object_transform(entry, x, y, ground, yaw)))
        spawned = {}
        for lift in (SPAWN_LIFT, SPAWN_RETRY_LIFT):
            batch = []
            for _, blueprint, target in pending:
                spawn = carla.Transform(carla.Location(x=target.location.x, y=target.location.y,
                                                       z=target.location.z + lift), target.rotation)
                batch.append(SpawnActor(blueprint, spawn).then(SetSimulatePhysics(FutureActor, False)))
            responses = self.client.apply_batch_sync(batch, False)
            failed = []
            for (key, blueprint, target), response in zip(pending, responses):
                if response.error:
                    failed.append((key, blueprint, target))
                    continue
                spawned[key] = response.actor_id
            pending = failed
            if not pending:
                break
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
        bbox = entry.get('bbox')
        if bbox is None and entry.get('bbox_tries', BBOX_TRIES) < BBOX_TRIES and entry.get('actor_id') is not None:
            entry['bbox_tries'] = entry.get('bbox_tries', 0) + 1
            actor = self.world.get_actor(entry['actor_id'])
            if actor is not None and actor.bounding_box.extent.z > 0.0:
                box = actor.bounding_box
                bbox = entry['bbox'] = (box.location.x, box.location.y, box.location.z, box.extent.z)
                self._blueprint_sizes[entry['blueprint']] = (
                    2.0 * box.extent.x, 2.0 * box.extent.y, 2.0 * box.extent.z)
        if bbox is None:
            walker = entry['blueprint'].startswith('walker.')
            bbox = (0.0, 0.0, 0.0, WALKER_HALF_HEIGHT) if walker else (0.0, 0.0, 0.0, 0.0)
        bx, by, bz, ez = bbox
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        location = carla.Location(x=x - (c * bx - s * by), y=y - (s * bx + c * by), z=ground - bz + ez)
        return carla.Transform(location, carla.Rotation(yaw=yaw))

    def _destroy_objects(self, keys):
        if not keys:
            return
        self.client.apply_batch([DestroyActor(self.objects[key]['actor_id']) for key in keys if key in self.objects])
        for key in keys:
            self.objects.pop(key, None)

    # ------------------------------------------------------------------ cleanup

    def _on_timer(self):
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
            config = DisplayConfig.load(self._config_file)
            if config.default_model['blueprint'] not in self._known_blueprints:
                raise ValueError("default vehicle model '{}' is not on the server".format(
                    config.default_model['blueprint']))
        except (OSError, ValueError, yaml.YAMLError) as e:
            log.error('display config {} not applied, keeping the previous one: {}'.format(self._config_file, e))
            return
        config.drop_unknown_blueprints(self._known_blueprints)
        for warning in config.warnings:
            log.warn(warning)
        previous_models = self.config.object_models
        previous_actors = self.config.display['object_actors']
        self.config = config
        self._camera_key = None
        log.info('display config reloaded: {}'.format(config.display_text()))
        car_model = config.object_models.get('car')
        if isinstance(car_model, list) and car_model != previous_models.get('car'):
            self._measure_car_blueprints(car_model)

        if not config.display['vehicles']:
            changed = list(self.vehicles)
        else:
            changed = [vehicle_id for vehicle_id, entry in self.vehicles.items()
                       if entry['model'] != config.vehicle_model(vehicle_id)]
        if changed:
            self._destroy_vehicles(changed)
            if config.display['vehicles']:
                log.info('vehicles {}: model changed, respawning'.format(changed))

        if not config.display['object_actors']:
            if self.objects:
                self._destroy_objects(list(self.objects))
                log.info('object actors cleared (object_actors off)')
        elif config.object_models != previous_models or not previous_actors:
            # object_models changed or actors were just turned on: respawn on the next message.
            if self.objects:
                self._destroy_objects(list(self.objects))
                log.info('object actors cleared for model refresh')

    def _destroy_vehicles(self, vehicle_ids):
        self.client.apply_batch([DestroyActor(self.vehicles[vehicle_id]['actor_id']) for vehicle_id in vehicle_ids])
        for vehicle_id in vehicle_ids:
            del self.vehicles[vehicle_id]

    def _forget_vanished(self):
        """Vehicles/objects destroyed by another client are spawned again with the next message."""
        snapshot = self.world.get_snapshot()
        if self.vehicles:
            vanished = [vehicle_id for vehicle_id, entry in self.vehicles.items()
                        if snapshot.frame > entry['spawn_frame'] + 1 and snapshot.find(entry['actor_id']) is None]
            for vehicle_id in vanished:
                del self.vehicles[vehicle_id]
            if vanished:
                self.get_logger().warn(
                    'vehicles {}: actors were destroyed by another client, respawning'.format(vanished))
        if self.objects:
            vanished = [key for key, entry in self.objects.items()
                        if snapshot.frame > entry['spawn_frame'] + 1 and snapshot.find(entry['actor_id']) is None]
            for key in vanished:
                del self.objects[key]
            if vanished:
                self.get_logger().warn(
                    '{} object actors were destroyed by another client, respawning'.format(len(vanished)))

    def _remove_stale(self, now):
        self.poses = {vehicle_id: pose for vehicle_id, pose in self.poses.items()
                      if now - pose[1] <= self.stale_timeout}
        stale = [vehicle_id for vehicle_id, entry in self.vehicles.items()
                 if entry['last_seen'] and now - entry['last_seen'] > self.stale_timeout]
        if stale:
            self._destroy_vehicles(stale)
            self.get_logger().info('vehicles {}: no data for {}s, destroyed'.format(stale, self.stale_timeout))
        stale_objects = [key for key, entry in self.objects.items()
                         if entry['last_seen'] and now - entry['last_seen'] > self.stale_timeout]
        if stale_objects:
            self._destroy_objects(stale_objects)
            self.get_logger().info('{} objects: no data for {}s, destroyed'.format(
                len(stale_objects), self.stale_timeout))

    def destroy_display(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(3.0)
        with self._lock:
            if self.client is None:
                return
            ids = [entry['actor_id'] for entry in self.vehicles.values()] + \
                  [entry['actor_id'] for entry in self.objects.values()]
            if not ids:
                return
            try:
                self.client.apply_batch_sync([DestroyActor(i) for i in ids], False)
                self.get_logger().info('destroyed {} teleop vehicles and {} object actors'.format(
                    len(self.vehicles), len(self.objects)))
            except RuntimeError as e:
                self.get_logger().error('failed to destroy teleop actors: {}'.format(e))
            self.vehicles = {}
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
        log = self.get_logger()
        mode = str(self._get('camera_mode')).strip().lower()
        target = int(self._get('camera_target_id'))
        if mode == 'vehicle':
            entry = self.vehicles.get(target)
            actor = snapshot.find(entry['actor_id']) if entry is not None else None
            if actor is not None:
                vehicle_tf = actor.get_transform()
            elif target in self.poses:
                vehicle_tf = self.poses[target][0]
            else:
                log.warn('camera: vehicle {} is not in {} (yet)'.format(target, self._get('input_topic')),
                         throttle_duration_sec=5.0)
                return
            self.spectator.set_transform(camera_transform(
                vehicle_tf, self._get('camera_view'), self._get('chase_distance'),
                self._get('chase_height'), self._get('chase_pitch'), self._get('top_height'),
                self._get('top_follow_yaw'), self._get('view_yaw_offset')))
        elif mode == 'infra':
            infra = self.infras.get(target)
            if infra is None:
                log.warn('camera: infra {} is not in {} (yet)'.format(target, self._get('input_topic')),
                         throttle_duration_sec=5.0)
                return
            key = (mode, target, infra)
            if key != self._camera_key:
                self.spectator.set_transform(self._infra_camera_transform(target, infra))
                self._camera_key = key
        else:
            self._camera_key = None

    def _infra_camera_transform(self, infra_id, infra):
        x, y, ground, scope = infra
        camera = self.config.infra_camera(infra_id)
        height = camera.get('height')
        if height is None:
            height = max(float(camera.get('min_height') or 0.0), 1.2 * scope * 0.5)
        offset = list(camera.get('offset') or [0.0, 0.0]) + [0.0, 0.0]
        pitch = max(-PITCH_LIMIT, min(PITCH_LIMIT, float(camera.get('pitch', -PITCH_LIMIT))))
        location = carla.Location(x=x + float(offset[0]), y=y - float(offset[1]), z=ground + float(height))
        return carla.Transform(location, carla.Rotation(pitch=pitch, yaw=float(camera.get('yaw', 0.0)) - 90.0))


def main(args=None):
    rclpy.init(args=args)
    node = TeleopDisplay()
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
        # KeyboardInterrupt here would leave the vehicles on the server.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_display()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
