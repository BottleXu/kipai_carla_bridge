"""
Ego pose from outside for mode.transform subscribe: the bridge moves its vehicle to it every tick.

  autoware: nav_msgs/Odometry of base_link in the Autoware map frame (osm | utm | carla, geo.MapToCarla)
  teleop:   display_info_msgs/DisplayInfoTransmit, the vehicle with vehicle_id (UTM52N [cm],
            heading [0.01 deg] compass)

The pose point is moved offset_x forward to the actor origin and put on the road surface (+ z_offset).
"""

import math
import os
import threading
import time

import carla
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.qos import HistoryPolicy, QoSProfile

from kiapi_carla_bridge.geo import (MapToCarla, UtmProjector, UtmToCarla, load_map_projector_info,
                                    load_opendrive_georeference, quaternion_yaw)

MAP_FRAME_ID = 'map'


def _share_path(path):
    path = os.path.expanduser(path)
    if not os.path.isabs(path):
        path = os.path.join(get_package_share_directory('kiapi_carla_bridge'), 'config', path)
    if not os.path.isfile(path):
        raise ValueError("map_projector_info '{}' not found".format(path))
    return path


def _utm_to_carla(carla_map, utm_origin, epsg):
    origin = utm_origin.replace(',', ' ').split()
    if origin:
        if len(origin) != 2:
            raise ValueError("utm_origin must be 'easting, northing', got '{}'".format(utm_origin))
        return UtmToCarla((float(origin[0]), float(origin[1]), 0.0), epsg=epsg)
    try:
        return load_opendrive_georeference(carla_map.to_opendrive()).utm_to_carla(epsg)
    except ValueError as e:
        raise ValueError('map {}: {}; set utm_origin to the CARLA origin in UTM'.format(carla_map.name, e))


class ExternalPose:

    def __init__(self, node, carla_map, subscribe):
        self.node = node
        self.carla_map = carla_map
        self.source = subscribe.source
        self.settings = subscribe.settings
        self.stale_timeout = subscribe.stale_timeout
        self.z_offset = subscribe.z_offset
        self.offset_x = self.settings['offset_x']
        self._lock = threading.Lock()
        self._latest = None
        self._frame_warned = False
        self._vehicle_seen = False

        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1)
        if self.source == 'autoware':
            self.map_to_carla = self._map_to_carla()
            self.description = 'autoware {} ({})'.format(self.settings['topic'], self.map_to_carla.description)
            node.create_subscription(Odometry, self.settings['topic'], self._on_odometry, qos)
        else:
            from display_info_msgs.msg import DisplayInfoTransmit
            self.utm_to_carla = _utm_to_carla(carla_map, self.settings['utm_origin'], UtmProjector().epsg)
            self.description = 'teleop {} vehicle_id {} ({})'.format(
                self.settings['topic'], self.settings['vehicle_id'], self.utm_to_carla.description)
            node.create_subscription(DisplayInfoTransmit, self.settings['topic'], self._on_display, qos)

    def _map_to_carla(self):
        frame = self.settings['map_frame']
        if frame == 'carla':
            return MapToCarla(frame)
        projector = load_map_projector_info(_share_path(self.settings['map_projector_info'])) \
            if frame == 'osm' else UtmProjector()
        return MapToCarla(frame, _utm_to_carla(self.carla_map, '', projector.epsg), projector,
                          self.settings['grid_convergence'])

    def _store(self, x, y, yaw):
        x += self.offset_x * math.cos(math.radians(yaw))
        y += self.offset_x * math.sin(math.radians(yaw))
        waypoint = self.carla_map.get_waypoint(carla.Location(x=x, y=y, z=0.0), project_to_road=True,
                                               lane_type=carla.LaneType.Any)
        z = (waypoint.transform.location.z if waypoint is not None else 0.0) + self.z_offset
        transform = carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(yaw=yaw))
        with self._lock:
            self._latest = (transform, time.monotonic())

    def _on_odometry(self, msg):
        if msg.header.frame_id != MAP_FRAME_ID:
            if not self._frame_warned:
                self._frame_warned = True
                self.node.get_logger().warn("{}: frame_id '{}' is not '{}', ignored".format(
                    self.settings['topic'], msg.header.frame_id, MAP_FRAME_ID))
            return
        pose = msg.pose.pose
        self._store(*self.map_to_carla.pose(pose.position.x, pose.position.y, quaternion_yaw(pose.orientation)))

    def _on_display(self, msg):
        for vehicle in msg.display_info.vehicle:
            if int(vehicle.vehicle_id) != self.settings['vehicle_id']:
                continue
            status = vehicle.vehicle_display.vehicle_status
            x, y = self.utm_to_carla(status.position.x * 0.01, status.position.y * 0.01)
            if not self._vehicle_seen:
                self._vehicle_seen = True
                self.node.get_logger().info('{}: vehicle_id {} found'.format(
                    self.settings['topic'], self.settings['vehicle_id']))
            self._store(x, y, status.orientation.heading * 0.01 - 90.0 + self.settings['heading_offset_deg'])
            return

    def latest(self):
        """(carla.Transform, age [s, wall clock]) of the latest pose, or None before the first one."""
        with self._lock:
            if self._latest is None:
                return None
            transform, stamp = self._latest
        return transform, time.monotonic() - stamp
