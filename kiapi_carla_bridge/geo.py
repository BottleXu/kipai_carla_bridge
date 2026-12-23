"""
Geodetic helpers: GNSS latitude/longitude/altitude to a UTM pose, and an Autoware map pose back to CARLA.
"""

import math
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from transforms3d.axangles import axangle2mat
from transforms3d.quaternions import mat2quat, quat2mat

from geometry_msgs.msg import Pose

UTM52N_EPSG = 32652

_NORTH_STEP_DEG = 1e-4


class UtmProjector:

    def __init__(self, epsg=UTM52N_EPSG, origin=(0.0, 0.0, 0.0), description=None):
        """origin: (easting, northing, altitude) subtracted from every pose."""
        # pyproj is only needed for the geo based mode.publish options.
        from pyproj import Transformer
        self.epsg = epsg
        self.origin = np.asarray(origin, dtype=float)
        self.description = description or 'UTM EPSG:{}'.format(epsg)
        self._transformer = Transformer.from_crs('EPSG:4326', 'EPSG:{}'.format(epsg), always_xy=True)
        self._inverse = None

    def to_geodetic(self, easting, northing):
        """Return (latitude, longitude) [deg] of a UTM position."""
        if self._inverse is None:
            from pyproj import Transformer
            self._inverse = Transformer.from_crs('EPSG:{}'.format(self.epsg), 'EPSG:4326', always_xy=True)
        longitude, latitude = self._inverse.transform(easting, northing)
        return latitude, longitude

    def to_utm(self, latitude, longitude):
        """Return (easting, northing) [m]."""
        easting, northing = self._transformer.transform(longitude, latitude)
        return easting, northing

    def convergence(self, latitude, longitude):
        """Angle from grid north to true north, clockwise positive [rad]."""
        e0, n0 = self.to_utm(latitude, longitude)
        e1, n1 = self.to_utm(latitude + _NORTH_STEP_DEG, longitude)
        return math.atan2(e1 - e0, n1 - n0)

    def vehicle_pose(self, latitude, longitude, altitude, orientation, lever_arm):
        """
        Vehicle pose in UTM (x easting, y northing, z altitude), minus the origin.

        orientation: geometry_msgs/Quaternion of the vehicle in the local ENU map frame.
        lever_arm: (x, y, z) of the GNSS antenna in the vehicle frame [m].
        """
        gamma = self.convergence(latitude, longitude)
        r_true = quat2mat([orientation.w, orientation.x, orientation.y, orientation.z])
        r_utm = axangle2mat([0.0, 0.0, 1.0], -gamma).dot(r_true)
        easting, northing = self.to_utm(latitude, longitude)
        position = np.array([easting, northing, altitude]) - self.origin - \
            r_utm.dot(np.asarray(lever_arm, dtype=float))
        quat = mat2quat(r_utm)

        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in position)
        pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = \
            (float(v) for v in quat)
        return pose


def utm_pose_to_carla_pose(utm_pose, projector, utm_to_carla, offset_z=0.0):
    """
    Vehicle pose in the projector UTM frame (origin subtracted) -> CARLA world pose in ROS convention.

    Inverse of UtmProjector.vehicle_pose followed by the map frame of mode.publish direct:
    position through utm_to_carla, z = altitude - OpenDRIVE offset z, orientation turned back by
    the grid convergence that vehicle_pose applied.
    """
    easting = float(utm_pose.position.x) + float(projector.origin[0])
    northing = float(utm_pose.position.y) + float(projector.origin[1])
    altitude = float(utm_pose.position.z) + float(projector.origin[2])
    carla_x, carla_y = utm_to_carla(easting, northing)
    latitude, longitude = projector.to_geodetic(easting, northing)
    gamma = projector.convergence(latitude, longitude)
    orientation = utm_pose.orientation
    rotation = axangle2mat([0.0, 0.0, 1.0], gamma).dot(
        quat2mat([orientation.w, orientation.x, orientation.y, orientation.z]))
    quat = mat2quat(rotation)

    pose = Pose()
    # ROS map of direct: x = CARLA x, y = -CARLA y, z = CARLA z.
    pose.position.x = float(carla_x)
    pose.position.y = float(-carla_y)
    pose.position.z = float(altitude - offset_z)
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = \
        (float(v) for v in quat)
    return pose


class OpenDriveGeoReference:
    """
    CARLA location -> (latitude, longitude, altitude) from the OpenDRIVE header of the map:
    geoReference proj string plus header offset, with CARLA y = -OpenDRIVE y.

    carla.Map.transform_to_geolocation only understands '+lat_0=... +lon_0=...' geo references and
    falls back to default values for proj strings such as '+proj=utm +zone=52 ...' (KIAPI), while
    the server side GNSS sensor follows the proj string.
    """

    def __init__(self, proj, offset=(0.0, 0.0, 0.0)):
        from pyproj import Transformer
        self.proj = proj
        self.offset = np.asarray(offset, dtype=float)
        self._transformer = Transformer.from_crs(proj, 'EPSG:4326', always_xy=True)
        self.description = "OpenDRIVE geoReference '{}' offset {}".format(proj, tuple(self.offset))

    def geolocation(self, x, y, z):
        """CARLA location [m] -> (latitude, longitude, altitude)."""
        longitude, latitude = self._transformer.transform(x + self.offset[0], -y + self.offset[1])
        return latitude, longitude, z + self.offset[2]

    def utm_to_carla(self, epsg=UTM52N_EPSG):
        """UtmToCarla for UTM coordinates of the given EPSG on this map."""
        return UtmToCarla(self.offset, proj=self.proj, epsg=epsg)


class UtmToCarla:
    """
    UTM easting/northing -> CARLA x, y: into the OpenDRIVE geoReference projection (identity when the map
    is in the same UTM zone), minus the header offset, with CARLA y = -OpenDRIVE y.
    """

    def __init__(self, offset, proj=None, epsg=UTM52N_EPSG):
        self.offset = np.asarray(offset, dtype=float)
        self._transformer = None
        if proj:
            from pyproj import CRS, Transformer
            if not CRS.from_user_input(proj).equals(CRS.from_epsg(epsg), ignore_axis_order=True):
                self._transformer = Transformer.from_crs('EPSG:{}'.format(epsg), proj, always_xy=True)
        self.description = 'UTM EPSG:{} -> CARLA, offset {}'.format(epsg, tuple(self.offset[:2]))

    def __call__(self, easting, northing):
        if self._transformer is not None:
            easting, northing = self._transformer.transform(easting, northing)
        return easting - self.offset[0], -(northing - self.offset[1])


MAP_FRAMES = ('osm', 'utm', 'carla')
# Grid convergence is cached per cell; it changes by about 0.006 deg per km near KIAPI.
_CONVERGENCE_CELL = 250.0


def quaternion_yaw(orientation):
    """Yaw [rad] of a geometry_msgs/Quaternion."""
    q = orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MapToCarla:
    """
    Autoware map frame -> CARLA x, y [m] and yaw [deg]: the inverse of the bridge ego pose of
    mode.publish osm_based_* (frame 'osm', map = UTM minus the map_projector_info origin),
    gnss/truth_utm ('utm', map = UTM) and direct ('carla', map = CARLA world in ROS convention).

    The bridge turns the CARLA orientation by -grid convergence into the UTM grid; grid_convergence
    undoes that, so that a pose published by the bridge comes back to the same CARLA pose.
    """

    def __init__(self, frame, utm_to_carla=None, projector=None, grid_convergence=True):
        if frame not in MAP_FRAMES:
            raise ValueError('map_frame must be one of {}, got {}'.format(', '.join(MAP_FRAMES), frame))
        self.frame = frame
        self.utm_to_carla = utm_to_carla
        self.projector = projector
        self.grid_convergence = bool(grid_convergence)
        self._convergence = {}
        if frame == 'carla':
            self.origin = (0.0, 0.0)
            self.description = 'map = CARLA world (ROS convention)'
            return
        if utm_to_carla is None or projector is None:
            raise ValueError("map_frame '{}' needs the map geo-reference and a UTM projector".format(frame))
        self.origin = (float(projector.origin[0]), float(projector.origin[1]))
        self.description = '{} map ({}) -> {}{}'.format(
            frame, projector.description, utm_to_carla.description,
            ', grid convergence' if self.grid_convergence else '')

    def _gamma(self, easting, northing):
        key = (round(easting / _CONVERGENCE_CELL), round(northing / _CONVERGENCE_CELL))
        gamma = self._convergence.get(key)
        if gamma is None:
            gamma = self.projector.convergence(*self.projector.to_geodetic(easting, northing))
            self._convergence[key] = gamma
        return gamma

    def point(self, x, y):
        """Map position [m] -> CARLA (x, y) [m]."""
        if self.frame == 'carla':
            return x, -y
        return self.utm_to_carla(x + self.origin[0], y + self.origin[1])

    def pose(self, x, y, yaw):
        """Map position [m] and yaw [rad] -> CARLA (x, y, yaw [deg])."""
        if self.frame == 'carla':
            return x, -y, -math.degrees(yaw)
        easting, northing = x + self.origin[0], y + self.origin[1]
        if self.grid_convergence:
            yaw += self._gamma(easting, northing)
        cx, cy = self.utm_to_carla(easting, northing)
        # Through a point ahead, so that a map projection different from the UTM zone also turns the yaw.
        ax, ay = self.utm_to_carla(easting + math.cos(yaw), northing + math.sin(yaw))
        return cx, cy, math.degrees(math.atan2(ay - cy, ax - cx))


def load_opendrive_georeference(xodr):
    """OpenDriveGeoReference of an OpenDRIVE string; ValueError if the header has no usable proj string."""
    try:
        header = ET.fromstring(xodr).find('{*}header')
    except ET.ParseError as e:
        raise ValueError('invalid OpenDRIVE: {}'.format(e))
    if header is None:
        raise ValueError('OpenDRIVE has no header')
    geo = header.find('{*}geoReference')
    proj = (geo.text or '').strip() if geo is not None else ''
    if '+proj=' not in proj:
        raise ValueError("geoReference '{}' is not a proj string".format(proj))
    offset = header.find('{*}offset')
    values = [float(offset.get(key, 0.0)) for key in ('x', 'y', 'z', 'hdg')] if offset is not None else [0.0] * 4
    if abs(values[3]) > 1e-9:
        raise ValueError('header offset hdg {} is not supported'.format(values[3]))
    try:
        return OpenDriveGeoReference(proj, values[:3])
    except Exception as e:  # pylint: disable=broad-except
        raise ValueError("geoReference '{}': {}".format(proj, e))


def utm_epsg(latitude, longitude):
    zone = int((longitude + 180.0) / 6.0) % 60 + 1
    return (32600 if latitude >= 0.0 else 32700) + zone


def load_map_projector_info(path):
    """UtmProjector for an Autoware map_projector_info.yaml (LocalCartesianUTM only)."""
    with open(path) as f:
        info = yaml.safe_load(f) or {}
    projector_type = info.get('projector_type')
    if projector_type != 'LocalCartesianUTM':
        raise ValueError("{}: projector_type must be 'LocalCartesianUTM', got '{}'".format(path, projector_type))
    try:
        origin = info['map_origin']
        latitude = float(origin['latitude'])
        longitude = float(origin['longitude'])
        altitude = float(origin.get('altitude', 0.0))
    except (KeyError, TypeError, ValueError) as e:
        raise ValueError('{}: invalid map_origin: {}'.format(path, e))

    epsg = utm_epsg(latitude, longitude)
    projector = UtmProjector(epsg, description='LocalCartesianUTM origin {}, {}, EPSG:{}'.format(
        latitude, longitude, epsg))
    easting, northing = projector.to_utm(latitude, longitude)
    projector.origin = np.array([easting, northing, altitude])
    return projector
