"""
Minimal CARLA <-> ROS 2 bridge.

1. get CARLA data: ego vehicle state (world snapshot) and sensor data (sensor.listen)
2. publish ROS messages: /clock, odometry, vehicle status, TF, sensor_msgs
3. subscribe ROS commands: carla_msgs/CarlaEgoVehicleControl
4. send CARLA commands: vehicle.apply_control + world.tick
"""

import math
import os
import random
import signal
import threading
import time

import numpy as np
from transforms3d.euler import euler2mat

import carla
import carla_common.transforms as trans

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from carla_msgs.msg import CarlaEgoVehicleControl, CarlaEgoVehicleStatus
from geometry_msgs.msg import Transform, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

from kiapi_carla_bridge.carla_916.bridge import sensors as bridge_sensors
from kiapi_carla_bridge.carla_916.bridge.sensors import make_header, make_transform_stamped, to_stamp
from kiapi_carla_bridge.carla_916.bridge.traffic import Traffic
from kiapi_carla_bridge.geo import (UtmProjector, load_map_projector_info, load_opendrive_georeference,
                                    utm_pose_to_carla_pose)
from kiapi_carla_bridge.modes import (GNSS_PUBLISH_MODES, OSM_PUBLISH_MODES, TRUTH_GEO_PUBLISH_MODES, describe,
                                      resolve_modes, to_bool)


def _clamp(value, low, high):
    return max(low, min(high, value))


class CarlaSimpleBridge(Node):

    def __init__(self):
        super().__init__('carla_simple_bridge',
                         allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)

        self.host = self._param('host', 'localhost')
        self.port = int(self._param('port', 2000))
        self.timeout = float(self._param('timeout', 10.0))
        self.town = str(self._param('town', '') or '')
        self.fixed_delta_seconds = float(self._param('fixed_delta_seconds', 0.05))
        self.tick_timeout = float(self._param('tick_timeout', 10.0))
        self.sensor_timeout = float(self._param('sensor_timeout', 1.0))
        self.role_name = str(self._param('role_name', 'ego_vehicle'))
        self.vehicle_filter = str(self._param('vehicle_filter', 'vehicle.tesla.model3'))
        self.spawn_point = str(self._param('spawn_point', '') or '')
        self.spawn_point_index = int(self._param('spawn_point_index', 0))
        self.enable_control = to_bool(self._param('enable_control', True))
        # true: ego vehicle drives with the CARLA Traffic Manager autopilot.
        self.autopilot = to_bool(self._param('autopilot', False))
        self._autopilot_active = False
        self._autopilot_request = None
        self._autopilot_lock = threading.Lock()
        if not self.has_parameter('autopilot'):
            self.declare_parameter('autopilot', self.autopilot)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.cmd_timeout = float(self._param('cmd_timeout', 0.5))
        self.wait_for_command = to_bool(self._param('wait_for_command', False))
        self.num_vehicles = int(self._param('num_vehicles', 0))
        self.num_walkers = int(self._param('num_walkers', 0))
        self.tm_port = int(self._param('tm_port', 8000))
        self.seed = int(self._param('seed', -1))
        # mode.* is resolved in setup(), where a bad selection ends the node with a message.
        self.modes = None
        self.passive = False
        self.attach = False
        self.transform = None
        self.publish = None
        self.pose_frame = 'map'

        self.topic_prefix = '/carla/' + self.role_name

        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.odom_pub = self.create_publisher(Odometry, self.topic_prefix + '/odometry', 10)
        self.status_pub = self.create_publisher(CarlaEgoVehicleStatus, self.topic_prefix + '/vehicle_status', 10)
        # geometry_msgs/TwistStamped in base_link, for consumers such as YABLOC input_vehicle_velocity.
        self.velocity_pub = self.create_publisher(TwistStamped, self.topic_prefix + '/velocity', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        self._cmd_lock = threading.Lock()
        self._cmd = None
        self._cmd_sim_time = None
        self._cmd_event = threading.Event()

        self.client = None
        self.world = None
        self.sync = False
        self.sim_time = 0.0
        self.vehicle = None
        self.vehicle_owned = False
        self.sensors = []
        self.gnss_sensor = None
        self.utm = None
        self.utm_to_carla = None
        self.carla_map = None
        self.geo_reference = None
        self.traffic = None
        self._settings_applied = False
        self._original_fixed_delta_seconds = None
        self._search_start = None
        self._missing_frames = 0
        self._stop = threading.Event()
        self._thread = None

    def _param(self, name, default):
        if not self.has_parameter(name):
            self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _map_projector_info_path(self):
        """mode.publish.map_projector_info resolved against share/kiapi_carla_bridge/config if relative."""
        path = os.path.expanduser(self.modes.map_projector_info)
        if not os.path.isabs(path):
            path = os.path.join(get_package_share_directory('kiapi_carla_bridge'), 'config', path)
        if not os.path.isfile(path):
            raise ValueError("mode.publish.map_projector_info '{}' not found".format(path))
        return path

    def _resolve_modes(self):
        if str(self._param('mode.transform', 'publish')).strip().lower() == 'subscribe':
            raise ValueError('mode.transform subscribe needs CARLA 0.10.0 (version:=010)')
        self.modes = resolve_modes(self._param)
        self.passive, self.attach = self.modes.passive, self.modes.attach
        self.attach_sensors, self.attach_timeout = self.modes.attach_sensors, self.modes.attach_timeout
        self.transform, self.publish = self.modes.transform, self.modes.publish
        # evaluate publishes map -> truth and map -> gnss; localization publishes map -> ego.
        self.pose_frame = 'map'
        if self.autopilot and self.enable_control:
            self.get_logger().info('autopilot: vehicle_control_cmd is not applied')
        # The subscription stays available so vehicle_control_cmd can be applied again if autopilot
        # is turned off while the bridge is running. _apply_control ignores commands during autopilot.
        if self.enable_control:
            self.create_subscription(CarlaEgoVehicleControl, self.topic_prefix + '/vehicle_control_cmd',
                                     self._on_control_cmd, 10)

    # ------------------------------------------------------------------ setup

    def setup(self):
        log = self.get_logger()
        self._resolve_modes()
        pose_source = self.modes.evaluate_truth_source if self.publish == 'evaluate' else self.publish
        if pose_source in ('gnss', 'truth_utm') or (self.publish == 'evaluate' and pose_source == 'direct'):
            self.utm = UtmProjector()
        elif pose_source in OSM_PUBLISH_MODES:
            self.utm = load_map_projector_info(self._map_projector_info_path())
        log.info('connecting to CARLA at {}:{}'.format(self.host, self.port))
        self.client = carla.Client(self.host, self.port)
        self.client.set_timeout(self.timeout)
        client_version = self.client.get_client_version()
        server_version = self.client.get_server_version()
        log.info('CARLA client {}, server {}'.format(client_version, server_version))
        if client_version != server_version:
            log.warn('CARLA client/server version mismatch: {} vs {}'.format(client_version, server_version))
        self.world = self.client.get_world()

        owns_world = not self.passive and not self.attach
        if not self.passive:
            settings = self.world.get_settings()
            self._original_fixed_delta_seconds = settings.fixed_delta_seconds
            if settings.synchronous_mode:
                # Loading a map while nobody ticks would hang.
                settings.synchronous_mode = False
                self.world.apply_settings(settings)

        if owns_world and self.town.lower() not in ('', 'none'):
            current = self.world.get_map().name.split('/')[-1]
            if current != self.town:
                log.info("loading map '{}' (current '{}')".format(self.town, current))
                self.world = self.client.load_world(self.town)

        if not self.passive:
            settings = self.world.get_settings()
            settings.synchronous_mode = True
            settings.fixed_delta_seconds = self.fixed_delta_seconds
            self.world.apply_settings(settings)
            self._settings_applied = True
            self.world.tick()

        self.sync = self.world.get_settings().synchronous_mode
        self.sim_time = self.world.get_snapshot().timestamp.elapsed_seconds
        self.carla_map = self.world.get_map()
        try:
            self.geo_reference = load_opendrive_georeference(self.carla_map.to_opendrive())
            if self.utm is not None:
                self.utm_to_carla = self.geo_reference.utm_to_carla(self.utm.epsg)
            if (self.publish in TRUTH_GEO_PUBLISH_MODES or
                    (self.publish == 'evaluate' and self.modes.evaluate_truth_source != 'direct')):
                log.info('mode.publish {} ({}): ego position via {}'.format(
                    self.publish, self.pose_frame, self.geo_reference.description))
            else:
                log.info('GNSS NavSatFix via {}'.format(self.geo_reference.description))
        except ValueError as e:
            if (self.publish in TRUTH_GEO_PUBLISH_MODES or
                    (self.publish == 'evaluate' and self.modes.evaluate_truth_source != 'direct')):
                log.warn('mode.publish {}: {}; using carla.Map.transform_to_geolocation'.format(
                    self.publish, e))
            else:
                log.warn('OpenDRIVE geoReference unavailable ({}); GNSS uses server lat/lon'.format(e))
        log.info('mode: {}; {} tick, {} vehicle, world {}'.format(
            describe(self.modes), 'passive' if self.passive else 'own', 'attach' if self.attach else 'own',
            'synchronous' if self.sync else 'asynchronous'))

        if self.transform == 'publish' and self.publish == 'evaluate':
            log.info('evaluate TF map -> truth ({}), map -> gnss{}; map -> {} from localization'.format(
                self.modes.evaluate_truth_source,
                ' ({})'.format(self.utm.description) if self.utm else '', self.role_name))
        elif self.transform == 'publish':
            log.info('ego pose TF {}{} -> {}'.format(
                self.pose_frame, ' ({})'.format(self.utm.description) if self.utm else '', self.role_name))
        else:
            log.info('ego pose TF disabled, odometry in {}'.format(self.pose_frame))
        if self.attach:
            self._send_static_tfs()
            self._search_start = time.monotonic()
            log.info("waiting for vehicle with role_name '{}'".format(self.role_name))
        else:
            self._spawn_ego_vehicle()
            self._setup_sensors()

        if self.num_vehicles > 0 or self.num_walkers > 0 or self.autopilot:
            if self.traffic is None:
                self.traffic = Traffic(self.client, self.world, log, tm_port=self.tm_port, seed=self.seed,
                                       owns_tick=not self.passive and self.sync)
            exclude = self.vehicle.get_transform().location if self.vehicle is not None else None
            self.traffic.spawn_vehicles(self.num_vehicles, exclude)
            self.traffic.spawn_walkers(self.num_walkers)
        self._enable_autopilot()

    def _enable_autopilot(self):
        """Register the ego vehicle with the Traffic Manager when autopilot is enabled."""
        if not self.autopilot or self.vehicle is None:
            return
        if self.traffic is None:
            self.traffic = Traffic(self.client, self.world, self.get_logger(), tm_port=self.tm_port,
                                   seed=self.seed, owns_tick=not self.passive and self.sync)
        self.vehicle.set_autopilot(True, self.traffic.tm_port)
        self._autopilot_active = True
        self.get_logger().info("ego vehicle '{}' drives with CARLA autopilot (Traffic Manager port {})".format(
            self.role_name, self.traffic.tm_port))

    def _on_set_parameters(self, params):
        """Accept a runtime change of autopilot (ros2 param set); the bridge loop applies it."""
        for param in params:
            if param.name == 'autopilot':
                with self._autopilot_lock:
                    self._autopilot_request = to_bool(param.value)
        return SetParametersResult(successful=True)

    def _apply_autopilot_request(self):
        with self._autopilot_lock:
            requested = self._autopilot_request
            self._autopilot_request = None
        if requested is None or requested == self.autopilot:
            return
        self.autopilot = requested
        if requested:
            self._enable_autopilot()
            if self.enable_control:
                self.get_logger().info('autopilot: vehicle_control_cmd is not applied')
            return
        if self.vehicle is not None and self._autopilot_active:
            port = self.traffic.tm_port if self.traffic is not None else self.tm_port
            self.vehicle.set_autopilot(False, port)
        self._autopilot_active = False
        self.get_logger().info("ego vehicle '{}' autopilot off{}".format(
            self.role_name, '; vehicle_control_cmd is applied again' if self.enable_control else ''))

    def start(self):
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _spawn_ego_vehicle(self):
        log = self.get_logger()
        for actor in self.world.get_actors().filter('vehicle.*'):
            if actor.attributes.get('role_name') == self.role_name:
                log.warn("a vehicle with role_name '{}' already exists (id {}); use operation_mode:=attach to "
                         "use it".format(self.role_name, actor.id))

        blueprints = self.world.get_blueprint_library().filter(self.vehicle_filter)
        if not blueprints:
            raise RuntimeError("no vehicle blueprint matches '{}'".format(self.vehicle_filter))
        blueprint = blueprints[0] if len(blueprints) == 1 else random.choice(blueprints)
        blueprint.set_attribute('role_name', self.role_name)

        if self.spawn_point:
            values = [float(v) for v in self.spawn_point.replace(' ', '').split(',')]
            if len(values) != 6:
                raise ValueError("spawn_point must be 'x,y,z,roll,pitch,yaw', got '{}'".format(self.spawn_point))
            transform = carla.Transform(carla.Location(x=values[0], y=values[1], z=values[2]),
                                        carla.Rotation(roll=values[3], pitch=values[4], yaw=values[5]))
            vehicle = self.world.try_spawn_actor(blueprint, transform)
        else:
            points = self.world.get_map().get_spawn_points()
            if not points:
                raise RuntimeError('map has no spawn points')
            start = self.spawn_point_index % len(points)
            vehicle = None
            for i in range(len(points)):
                vehicle = self.world.try_spawn_actor(blueprint, points[(start + i) % len(points)])
                if vehicle is not None:
                    break
        if vehicle is None:
            raise RuntimeError('failed to spawn the ego vehicle (spawn point occupied?)')

        self.vehicle = vehicle
        self.vehicle_owned = True
        log.info("spawned ego vehicle '{}' {} (id {})".format(self.role_name, vehicle.type_id, vehicle.id))

    def _sensor_configs(self):
        # Empty YAML lists (sensor_names: []) are not typed by ROS 2 and raise
        # "parameter is not initialized"; treat that as no sensors.
        names = None
        if self.has_parameter('sensor_names'):
            try:
                names = self.get_parameter('sensor_names').value
            except Exception:  # pylint: disable=broad-except
                names = None
        if not names:
            names = sorted({key.split('.')[0] for key in self.get_parameters_by_prefix('sensors')})
        configs = []
        for name in names:
            params = self.get_parameters_by_prefix('sensors.' + name)
            if 'type' not in params:
                self.get_logger().warn("sensor '{}' has no type, skipped".format(name))
                continue
            spawn = list(params['spawn_point'].value) if 'spawn_point' in params else [0.0] * 6
            if len(spawn) != 6:
                raise ValueError("sensors.{}.spawn_point must have 6 values".format(name))
            attributes = {key[len('attributes.'):]: param.value for key, param in params.items()
                          if key.startswith('attributes.')}
            configs.append((name, params['type'].value, [float(v) for v in spawn], attributes))
        return configs

    def _setup_sensors(self):
        log = self.get_logger()
        if self.passive:
            # The ticking client may have changed the mode since startup.
            self.sync = self.world.get_settings().synchronous_mode
        if self.attach and self.attach_sensors == 'existing':
            vehicle_transform = self.vehicle.get_transform()
            for actor in self.world.get_actors().filter('sensor.*'):
                if actor.parent is None or actor.parent.id != self.vehicle.id:
                    continue
                sensor_id = actor.attributes.get('role_name') or \
                    '{}_{}'.format(actor.type_id.split('.')[-1], actor.id)
                relative = bridge_sensors.relative_ros_transform(vehicle_transform, actor.get_transform())
                sensor = bridge_sensors.create_sensor(self, actor, sensor_id, self.role_name,
                                                      self.topic_prefix, relative, owned=False)
                if sensor is None:
                    log.info('existing sensor {} (id {}) not supported, skipped'.format(actor.type_id, actor.id))
                    continue
                self.sensors.append(sensor)
        else:
            library = self.world.get_blueprint_library()
            for name, type_id, spawn, attributes in self._sensor_configs():
                if bridge_sensors.sensor_class(type_id) is None:
                    log.warn("sensor '{}': type '{}' not supported, skipped".format(name, type_id))
                    continue
                blueprint = library.find(type_id)
                blueprint.set_attribute('role_name', name)
                for key, value in attributes.items():
                    if blueprint.has_attribute(key):
                        blueprint.set_attribute(key, str(value))
                    else:
                        log.warn("sensor '{}': unknown attribute '{}'".format(name, key))
                transform = carla.Transform(carla.Location(x=spawn[0], y=spawn[1], z=spawn[2]),
                                            carla.Rotation(roll=spawn[3], pitch=spawn[4], yaw=spawn[5]))
                actor = self.world.spawn_actor(blueprint, transform, attach_to=self.vehicle)
                relative = trans.carla_transform_to_ros_transform(transform)
                sensor = bridge_sensors.create_sensor(self, actor, name, self.role_name,
                                                      self.topic_prefix, relative, owned=True)
                self.sensors.append(sensor)

        for sensor in self.sensors:
            if isinstance(sensor, bridge_sensors.GnssSensor):
                sensor.geo_reference = self.geo_reference
            sensor.start(direct_publish=not self.sync)
            log.info('sensor {} ({}) -> {}'.format(sensor.sensor_id, sensor.actor.type_id, sensor.topic))
        self.gnss_sensor = next((s for s in self.sensors if isinstance(s, bridge_sensors.GnssSensor)), None)
        if self.publish in GNSS_PUBLISH_MODES or self.publish == 'evaluate':
            if self.gnss_sensor is None:
                raise ValueError("mode.publish '{}' needs a sensor.other.gnss sensor".format(self.publish))
            if self.publish == 'evaluate':
                log.info('mode.publish evaluate: map -> gnss from sensor {}'.format(self.gnss_sensor.sensor_id))
            else:
                log.info('mode.publish {}: ego pose from sensor {}'.format(self.publish, self.gnss_sensor.sensor_id))
        self._send_static_tfs()

    def _send_static_tfs(self):
        # The rclpy StaticTransformBroadcaster latches only the last message, so every
        # static transform has to go out in a single sendTransform call.
        static_tfs = []
        for sensor in self.sensors:
            static_tfs.extend(sensor.static_transforms(self.sim_time))
        if static_tfs:
            self.static_tf_broadcaster.sendTransform(static_tfs)

    # ------------------------------------------------------------------ loop

    def _loop(self):
        log = self.get_logger()
        while not self._stop.is_set() and rclpy.ok():
            try:
                if self.passive:
                    snapshot = self.world.wait_for_tick(self.tick_timeout)
                    frame = snapshot.frame
                else:
                    self._apply_autopilot_request()
                    self._apply_control()
                    frame = self.world.tick(self.tick_timeout)
                    snapshot = self.world.get_snapshot()
                self._cmd_event.clear()
                self.sim_time = snapshot.timestamp.elapsed_seconds
                self.clock_pub.publish(Clock(clock=to_stamp(self.sim_time)))

                if not self._check_vehicle(snapshot):
                    continue

                # The ego pose goes out before the camera/LiDAR data of the same frame. The GNSS based
                # publish modes only wait for the GNSS sensor first, so that they use this frame's fix.
                delta = snapshot.timestamp.delta_seconds
                gnss_first = self.sync and (self.publish in GNSS_PUBLISH_MODES or self.publish == 'evaluate')
                if gnss_first:
                    self.gnss_sensor.update(frame, self.sim_time, delta, self.sensor_timeout)
                self._publish_vehicle(snapshot)
                if self.sync:
                    for sensor in self.sensors:
                        if not (gnss_first and sensor is self.gnss_sensor):
                            sensor.update(frame, self.sim_time, delta, self.sensor_timeout)

                if self.passive:
                    self._apply_autopilot_request()
                    self._apply_control()
                elif self.wait_for_command and self.enable_control:
                    self._wait_for_command()
            except RuntimeError as e:
                if self._stop.is_set():
                    break
                log.error('CARLA error: {}'.format(e), throttle_duration_sec=5.0)
            except Exception as e:  # pylint: disable=broad-except
                log.fatal('bridge loop failed: {}'.format(e))
                self._request_shutdown()
                break

    def _request_shutdown(self):
        self._stop.set()
        try:
            rclpy.shutdown()
        except Exception:  # pylint: disable=broad-except
            pass

    def _check_vehicle(self, snapshot):
        """Return True if the ego vehicle is available for this frame."""
        log = self.get_logger()
        if self.vehicle is not None:
            if snapshot.find(self.vehicle.id) is not None:
                self._missing_frames = 0
                return True
            # Actor.is_alive is cached on the client and stays True when another client
            # destroys the actor, so rely on the snapshot and a server lookup instead.
            self._missing_frames += 1
            if self._missing_frames < 20 and self.world.get_actor(self.vehicle.id) is not None:
                return False
            self._missing_frames = 0
            if not self.attach:
                log.fatal('ego vehicle was destroyed by another client')
                self._request_shutdown()
                return False
            log.warn("vehicle '{}' disappeared, waiting for it again".format(self.role_name))
            for sensor in self.sensors:
                sensor.destroy()
            self.sensors = []
            self.gnss_sensor = None
            self.vehicle = None
            self._search_start = time.monotonic()
            return False

        if not self.attach:
            return False
        for actor in self.world.get_actors().filter('vehicle.*'):
            if actor.attributes.get('role_name') == self.role_name:
                self.vehicle = actor
                self.vehicle_owned = False
                log.info("attached to vehicle '{}' {} (id {})".format(self.role_name, actor.type_id, actor.id))
                self._enable_autopilot()
                self._setup_sensors()
                return False
        if time.monotonic() - self._search_start > self.attach_timeout:
            log.fatal("no vehicle with role_name '{}' within {}s".format(self.role_name, self.attach_timeout))
            self._request_shutdown()
        return False

    def _publish_vehicle(self, snapshot):
        actor_snapshot = snapshot.find(self.vehicle.id)
        transform = actor_snapshot.get_transform()
        velocity = actor_snapshot.get_velocity()
        angular = actor_snapshot.get_angular_velocity()
        acceleration = actor_snapshot.get_acceleration()
        stamp_sec = self.sim_time

        pose = trans.carla_transform_to_ros_pose(transform)
        rotation = euler2mat(*trans.carla_rotation_to_RPY(transform.rotation))
        v_world = np.array([velocity.x, -velocity.y, velocity.z])
        w_world = np.array([math.radians(angular.x), -math.radians(angular.y), -math.radians(angular.z)])
        v_body = rotation.T.dot(v_world)
        w_body = rotation.T.dot(w_world)

        velocity_msg = TwistStamped()
        velocity_msg.header = make_header('base_link', stamp_sec)
        velocity_msg.twist.linear.x, velocity_msg.twist.linear.y, velocity_msg.twist.linear.z = \
            (float(v) for v in v_body)
        velocity_msg.twist.angular.x, velocity_msg.twist.angular.y, velocity_msg.twist.angular.z = \
            (float(w) for w in w_body)
        self.velocity_pub.publish(velocity_msg)

        if self.publish == 'evaluate':
            self._publish_evaluate(transform, pose, v_body, w_body, stamp_sec)
            ego_pose = None
        elif self.publish in GNSS_PUBLISH_MODES:
            ego_pose = self._utm_pose(pose)
        elif self.publish in TRUTH_GEO_PUBLISH_MODES:
            ego_pose = self._truth_geo_pose(transform.location, pose)
        else:
            ego_pose = pose
        if ego_pose is not None:
            self._publish_ego_pose(ego_pose, v_body, w_body, stamp_sec)

        control = self.vehicle.get_control()
        status = CarlaEgoVehicleStatus()
        status.header = make_header(self.role_name, stamp_sec)
        status.velocity = float(np.linalg.norm(v_world))
        status.acceleration.linear.x = acceleration.x
        status.acceleration.linear.y = -acceleration.y
        status.acceleration.linear.z = acceleration.z
        status.orientation = pose.orientation
        status.control.throttle = control.throttle
        status.control.steer = control.steer
        status.control.brake = control.brake
        status.control.hand_brake = control.hand_brake
        status.control.reverse = control.reverse
        status.control.gear = control.gear
        status.control.manual_gear_shift = control.manual_gear_shift
        self.status_pub.publish(status)

    def _pose_from_source(self, source, transform, carla_pose):
        """Pose of `source` (a publish mode other than evaluate) in that mode's map frame."""
        if source in GNSS_PUBLISH_MODES:
            return self._utm_pose(carla_pose)
        if source in TRUTH_GEO_PUBLISH_MODES:
            return self._truth_geo_pose(transform.location, carla_pose)
        return carla_pose

    def _gnss_map_pose(self, carla_pose):
        """GNSS vehicle pose in the evaluate map frame, or None before the first fix."""
        utm_pose = self._utm_pose(carla_pose)
        if utm_pose is None or self.modes.evaluate_truth_source != 'direct':
            return utm_pose
        if self.utm_to_carla is None or self.geo_reference is None:
            self.get_logger().warn('mode.publish evaluate: OpenDRIVE geoReference unavailable, '
                                   'no map -> gnss in CARLA coordinates', throttle_duration_sec=5.0)
            return None
        return utm_pose_to_carla_pose(utm_pose, self.utm, self.utm_to_carla, float(self.geo_reference.offset[2]))

    def _publish_evaluate(self, transform, carla_pose, v_body, w_body, stamp_sec):
        """Odometry of truth, and TF map -> truth plus map -> gnss. Localization publishes map -> ego."""
        truth_pose = self._pose_from_source(self.modes.evaluate_truth_source, transform, carla_pose)
        gnss_pose = self._gnss_map_pose(carla_pose)
        if truth_pose is not None:
            self._publish_odometry(truth_pose, v_body, w_body, stamp_sec, 'truth')
        if self.transform != 'publish':
            return
        transforms = []
        if truth_pose is not None:
            transforms.append(self._pose_transform('map', 'truth', truth_pose, stamp_sec))
        if gnss_pose is not None:
            transforms.append(self._pose_transform('map', 'gnss', gnss_pose, stamp_sec))
        if transforms:
            self.tf_broadcaster.sendTransform(transforms)

    def _utm_pose(self, truth_pose):
        """Ego pose in UTM (minus the map origin) from the latest GNSS fix, or None before the first fix."""
        fix = self.gnss_sensor.latest_fix
        if fix is None:
            self.get_logger().warn('mode.publish {}: waiting for the first GNSS fix'.format(
                self.publish), throttle_duration_sec=5.0)
            return None
        lever = self.gnss_sensor.relative_transform.translation
        return self.utm.vehicle_pose(fix[0], fix[1], fix[2], truth_pose.orientation,
                                     (lever.x, lever.y, lever.z))

    def _truth_geo_pose(self, location, truth_pose):
        """Ego pose in UTM (minus the map origin) from the snapshot location via the map geo-reference."""
        if self.geo_reference is not None:
            latitude, longitude, altitude = self.geo_reference.geolocation(location.x, location.y, location.z)
        else:
            geo = self.carla_map.transform_to_geolocation(location)
            latitude, longitude, altitude = geo.latitude, geo.longitude, geo.altitude
        return self.utm.vehicle_pose(latitude, longitude, altitude, truth_pose.orientation, (0.0, 0.0, 0.0))

    def _publish_odometry(self, pose, v_body, w_body, stamp_sec, child_frame):
        odom = Odometry()
        odom.header = make_header(self.pose_frame, stamp_sec)
        odom.child_frame_id = child_frame
        odom.pose.pose = pose
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = \
            (float(v) for v in v_body)
        odom.twist.twist.angular.x, odom.twist.twist.angular.y, odom.twist.twist.angular.z = \
            (float(w) for w in w_body)
        self.odom_pub.publish(odom)

    def _pose_transform(self, parent, child, pose, stamp_sec):
        tf = TransformStamped()
        tf.header = make_header(parent, stamp_sec)
        tf.child_frame_id = child
        tf.transform = Transform()
        tf.transform.translation.x = pose.position.x
        tf.transform.translation.y = pose.position.y
        tf.transform.translation.z = pose.position.z
        tf.transform.rotation = pose.orientation
        return tf

    def _publish_ego_pose(self, pose, v_body, w_body, stamp_sec):
        self._publish_odometry(pose, v_body, w_body, stamp_sec, self.role_name)
        if self.transform == 'publish':
            self.tf_broadcaster.sendTransform(
                self._pose_transform(self.pose_frame, self.role_name, pose, stamp_sec))

    # ------------------------------------------------------------------ control

    def _on_control_cmd(self, msg):
        with self._cmd_lock:
            self._cmd = msg
            self._cmd_sim_time = self.sim_time
        self._cmd_event.set()

    def _apply_control(self):
        if not self.enable_control or self.autopilot or self.vehicle is None:
            return
        with self._cmd_lock:
            cmd = self._cmd
            cmd_time = self._cmd_sim_time

        if cmd is None or self.sim_time - cmd_time > self.cmd_timeout:
            if cmd is None and not self.vehicle_owned:
                # Do not override the other client's control before we got a command.
                return
            if cmd is not None:
                self.get_logger().warn('no vehicle_control_cmd for {:.2f}s, braking'.format(
                    self.sim_time - cmd_time), throttle_duration_sec=5.0)
            control = carla.VehicleControl(throttle=0.0, steer=0.0, brake=1.0)
        else:
            control = carla.VehicleControl(
                throttle=_clamp(cmd.throttle, 0.0, 1.0),
                steer=_clamp(cmd.steer, -1.0, 1.0),
                brake=_clamp(cmd.brake, 0.0, 1.0),
                hand_brake=bool(cmd.hand_brake),
                reverse=bool(cmd.reverse),
                manual_gear_shift=bool(cmd.manual_gear_shift),
                gear=int(cmd.gear))
        self.vehicle.apply_control(control)

    def _wait_for_command(self):
        waited = 0.0
        while not self._stop.is_set() and rclpy.ok():
            if self._cmd_event.wait(0.1):
                return
            waited += 0.1
            if waited >= 5.0:
                self.get_logger().warn('wait_for_command: still waiting for vehicle_control_cmd')
                waited = 0.0

    # ------------------------------------------------------------------ shutdown

    def destroy_bridge(self):
        log = self.get_logger()
        self._stop.set()
        if self._thread is not None:
            self._thread.join(self.tick_timeout + self.sensor_timeout * (len(self.sensors) + 1) + 1.0)

        for sensor in self.sensors:
            sensor.stop()

        if self._settings_applied:
            try:
                settings = self.world.get_settings()
                settings.synchronous_mode = False
                settings.fixed_delta_seconds = self._original_fixed_delta_seconds
                self.world.apply_settings(settings)
                log.info('restored asynchronous mode')
            except RuntimeError as e:
                log.error('failed to restore world settings: {}'.format(e))
        if self.traffic is not None:
            self.traffic.release_tm_sync()
            self.traffic.destroy()

        for sensor in self.sensors:
            sensor.destroy()
        self.sensors = []
        if self.vehicle is not None and not self.vehicle_owned and self._autopilot_active:
            try:
                self.vehicle.set_autopilot(False, self.traffic.tm_port)
                log.info('ego vehicle autopilot off')
            except RuntimeError as e:
                log.error('failed to turn the ego vehicle autopilot off: {}'.format(e))
        if self.vehicle is not None and self.vehicle_owned:
            try:
                self.vehicle.destroy()
                log.info('destroyed ego vehicle')
            except RuntimeError as e:
                log.error('failed to destroy ego vehicle: {}'.format(e))
        self.vehicle = None


def main(args=None):
    rclpy.init(args=args)
    node = CarlaSimpleBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        node.setup()
        node.start()
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:  # pylint: disable=broad-except
        node.get_logger().fatal('{}'.format(e))
    finally:
        # Ctrl+C under ros2 launch delivers SIGINT twice (terminal and launch); a second
        # KeyboardInterrupt here would leave the vehicle and sensors on the server.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_bridge()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
