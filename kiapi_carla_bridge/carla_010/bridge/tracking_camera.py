"""
Spectator tracking camera for kiapi_carla_bridge.

Moves the CARLA spectator (the view of the server window) with the ego vehicle every
simulation frame. It only follows the server ticks (wait_for_tick), so it runs next to the
bridge in synchronous mode as well as on an asynchronous server.

Views:
  top:   look straight down from top_height above the vehicle
  chase: chase_distance behind and chase_height above the vehicle, looking along its heading
  free:  leave the spectator alone (moved by the carla_gui buttons or the server window)
view_yaw_offset turns the camera around the vehicle (chase) or the picture (top).

Parameters can be changed at runtime, e.g.
  ros2 param set /carla_simple_tracking_camera view chase
"""

import math
import threading
import time

import carla

import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from kiapi_carla_bridge.carla_010.bridge.view_params import VIEW_NUMBERS, view_param_error

VIEWS = ('top', 'chase', 'free')


def _to_bool(value):
    if isinstance(value, str):
        return value.strip().lower() in ('true', '1', 'yes', 'on')
    return bool(value)


class TrackingCamera(Node):

    def __init__(self):
        super().__init__('carla_simple_tracking_camera')
        dynamic = ParameterDescriptor(dynamic_typing=True)
        for name, default in (('host', '192.168.13.7'), ('port', 2000), ('timeout', 10.0),
                              ('role_name', 'ego_vehicle'), ('view', 'chase'),
                              ('top_height', 50.0), ('top_follow_yaw', False),
                              ('chase_distance', 8.0), ('chase_height', 3.0), ('chase_pitch', -15.0),
                              ('view_yaw_offset', 0.0)):
            self.declare_parameter(name, default, dynamic)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.host = str(self._get('host'))
        self.port = int(self._get('port'))
        self.timeout = float(self._get('timeout'))
        self.role_name = str(self._get('role_name'))

        self.client = None
        self.world = None
        self.spectator = None
        self.vehicle_id = None
        self._last_search = 0.0
        self._stop = threading.Event()
        self._thread = None

    def _get(self, name):
        return self.get_parameter(name).value

    def _on_set_parameters(self, params):
        for param in params:
            if param.name == 'view' and str(param.value).strip().lower() not in VIEWS:
                return SetParametersResult(successful=False,
                                           reason='view must be one of {}'.format(', '.join(VIEWS)))
            error = view_param_error(param.name, param.value)
            if error:
                return SetParametersResult(successful=False, reason=error)
        return SetParametersResult(successful=True)

    def setup(self):
        if str(self._get('view')).strip().lower() not in VIEWS:
            raise ValueError("view must be one of {}, got '{}'".format(', '.join(VIEWS), self._get('view')))
        for name in VIEW_NUMBERS:
            error = view_param_error(name, self._get(name))
            if error:
                raise ValueError(error)
        self.get_logger().info('connecting to CARLA at {}:{}'.format(self.host, self.port))
        self.client = carla.Client(self.host, self.port)
        self.client.set_timeout(self.timeout)
        from kiapi_carla_bridge.carla_010.client_compat import is_ue5_client, ue5_client_error
        client_version = self.client.get_client_version()
        if not is_ue5_client(client_version):
            raise RuntimeError(ue5_client_error(client_version) + ' (or launch with version:=916)')
        self.world = self.client.get_world()
        self.spectator = self.world.get_spectator()
        self.get_logger().info("tracking vehicle '{}' with view '{}'".format(self.role_name, self._get('view')))

    def start(self):
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            try:
                self._thread.join(3.0)
            except KeyboardInterrupt:
                # Ctrl+C under ros2 launch delivers SIGINT twice (terminal and launch).
                pass

    def _loop(self):
        log = self.get_logger()
        while not self._stop.is_set() and rclpy.ok():
            try:
                snapshot = self.world.wait_for_tick(2.0)
            except RuntimeError:
                log.warn('no tick from the CARLA server (synchronous mode without a ticking client?)',
                         throttle_duration_sec=10.0)
                continue
            try:
                if snapshot.id != self.world.id:
                    # A map (re)load starts a new episode with a new spectator actor.
                    log.info('map changed, switching to the new world')
                    self.world = self.client.get_world()
                    self.spectator = self.world.get_spectator()
                    self.vehicle_id = None
                    self._last_search = 0.0
                if time.monotonic() - self._last_search >= 1.0:
                    self._find_vehicle(snapshot)
                if str(self._get('view')).strip().lower() == 'free':
                    continue
                vehicle = snapshot.find(self.vehicle_id) if self.vehicle_id is not None else None
                if vehicle is not None:
                    self.spectator.set_transform(self._camera_transform(vehicle.get_transform()))
            except RuntimeError as e:
                log.error('CARLA error: {}'.format(e), throttle_duration_sec=5.0)

    def _find_vehicle(self, snapshot):
        # Rescanned while following: the tracking camera may start before the bridge spawns
        # its vehicle, and a stale vehicle with the same role_name may be left on the server.
        self._last_search = time.monotonic()
        candidates = [actor for actor in self.world.get_actors().filter('vehicle.*')
                      if actor.attributes.get('role_name') == self.role_name and snapshot.find(actor.id)]
        if not candidates:
            if self.vehicle_id is not None:
                self.get_logger().warn("vehicle '{}' disappeared".format(self.role_name))
                self.vehicle_id = None
            self.get_logger().info("waiting for vehicle with role_name '{}'".format(self.role_name),
                                   throttle_duration_sec=10.0)
            return
        newest = max(candidates, key=lambda actor: actor.id)
        if newest.id != self.vehicle_id:
            self.vehicle_id = newest.id
            extra = ' ({} vehicles with this role_name, using the newest)'.format(len(candidates)) \
                if len(candidates) > 1 else ''
            self.get_logger().info("following '{}' {} (id {}){}".format(
                self.role_name, newest.type_id, newest.id, extra))

    def _camera_transform(self, vehicle_tf):
        return camera_transform(vehicle_tf, self._get('view'), self._get('chase_distance'),
                                self._get('chase_height'), self._get('chase_pitch'), self._get('top_height'),
                                self._get('top_follow_yaw'), self._get('view_yaw_offset'))


def camera_transform(vehicle_tf, view, chase_distance=8.0, chase_height=3.0, chase_pitch=-15.0,
                     top_height=50.0, top_follow_yaw=False, yaw_offset=0.0):
    """Spectator transform of a view ('top' or 'chase') on a vehicle transform.

    yaw_offset [deg]: chase orbits the camera around the vehicle, top turns the picture."""
    loc = vehicle_tf.location
    yaw = vehicle_tf.rotation.yaw
    if str(view).strip().lower() == 'chase':
        distance = float(chase_distance)
        camera_yaw = yaw + float(yaw_offset)
        location = carla.Location(x=loc.x - distance * math.cos(math.radians(camera_yaw)),
                                  y=loc.y - distance * math.sin(math.radians(camera_yaw)),
                                  z=loc.z + float(chase_height))
        return carla.Transform(location, carla.Rotation(pitch=float(chase_pitch), yaw=camera_yaw))
    location = carla.Location(x=loc.x, y=loc.y, z=loc.z + float(top_height))
    top_yaw = (yaw if _to_bool(top_follow_yaw) else 0.0) + float(yaw_offset)
    # Exactly -90 deg is gimbal locked: the server turns part of the yaw into roll.
    return carla.Transform(location, carla.Rotation(pitch=-89.9, yaw=top_yaw))


def main(args=None):
    rclpy.init(args=args)
    node = TrackingCamera()
    try:
        node.setup()
        node.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:  # pylint: disable=broad-except
        node.get_logger().fatal('{}'.format(e))
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
