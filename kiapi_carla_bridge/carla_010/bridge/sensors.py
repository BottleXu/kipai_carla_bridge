"""
CARLA sensor wrappers: receive sensor data from CARLA and publish it as ROS 2 messages.
"""

import array
import math
import queue
import threading
import time

import numpy as np
from transforms3d.euler import euler2quat
from transforms3d.quaternions import mat2quat

import carla
import carla_common.transforms as trans

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Transform, TransformStamped
from sensor_msgs.msg import CameraInfo, Image, Imu, NavSatFix, NavSatStatus, PointCloud2, PointField
from std_msgs.msg import Header

# Rotation from the camera body frame (x forward, y left, z up) to the optical frame
# (z forward, x right, y down).
_OPTICAL_QUAT = mat2quat(np.array([[0, 0, 1],
                                   [-1, 0, 0],
                                   [0, -1, 0]], dtype=float))


def to_stamp(seconds):
    sec = int(math.floor(seconds))
    return Time(sec=sec, nanosec=int((seconds - sec) * 1e9))


def make_header(frame_id, seconds):
    return Header(frame_id=frame_id, stamp=to_stamp(seconds))


def make_transform_stamped(parent, child, ros_transform, seconds):
    msg = TransformStamped()
    msg.header = make_header(parent, seconds)
    msg.child_frame_id = child
    msg.transform = ros_transform
    return msg


class BridgeSensor:
    """
    Base class. Data arriving from CARLA is either queued (synchronous mode, published from
    the tick loop with frame matching) or published directly (asynchronous mode).
    """

    def __init__(self, node, actor, sensor_id, parent_frame, topic_prefix, relative_transform, owned):
        self.node = node
        self.actor = actor
        self.sensor_id = sensor_id
        self.frame_id = parent_frame + '/' + sensor_id
        self.parent_frame = parent_frame
        self.topic = topic_prefix + '/' + sensor_id
        self.relative_transform = relative_transform  # geometry_msgs/Transform, ROS convention
        self.owned = owned
        self.direct_publish = False

        self._queue = queue.Queue()
        self._active = threading.Event()
        self._listening = False
        self._last_warn = 0.0
        self._next_expected_time = None
        try:
            self._sensor_tick = float(actor.attributes.get('sensor_tick', 0.0))
        except ValueError:
            self._sensor_tick = 0.0

    def static_transforms(self, seconds):
        return [make_transform_stamped(self.parent_frame, self.frame_id, self.relative_transform, seconds)]

    def start(self, direct_publish):
        self.direct_publish = direct_publish
        self._active.set()
        self.actor.listen(self._on_data)
        self._listening = True

    def _on_data(self, data):
        if not self._active.is_set():
            return
        if self.direct_publish:
            try:
                self.publish(data)
            except Exception as e:  # pylint: disable=broad-except
                self.node.get_logger().warn('{}: publish failed: {}'.format(self.sensor_id, e))
        else:
            self._queue.put(data)

    def update(self, frame, sim_time, delta, timeout):
        """
        Publish queued data up to `frame` (synchronous mode).

        Blocks up to `timeout` seconds only if the sensor is expected to produce data in this
        frame. With sensor_tick > 0, CARLA may fire one frame later than the nominal time, so
        the sensor is only waited for half a frame after its nominal time; otherwise queued
        data is published without blocking. Late data from an earlier frame moves the next
        nominal time forward, so the wait is re-evaluated after each published measurement.
        """
        expected = self._sensor_tick <= 0.0 or self._next_expected_time is None or \
            sim_time >= self._next_expected_time + 0.5 * delta
        deadline = time.monotonic() + (timeout if expected else 0.0)
        received = False
        while True:
            remaining = deadline - time.monotonic()
            try:
                if remaining > 0.0:
                    data = self._queue.get(timeout=remaining)
                else:
                    data = self._queue.get_nowait()
            except queue.Empty:
                if expected and not received and time.monotonic() - self._last_warn > 5.0:
                    self._last_warn = time.monotonic()
                    self.node.get_logger().warn('{}: no data for frame {}'.format(self.sensor_id, frame))
                return
            if self._sensor_tick > 0.0:
                self._next_expected_time = data.timestamp + self._sensor_tick
            self.publish(data)
            still_expected = self._sensor_tick <= 0.0 or \
                sim_time >= self._next_expected_time + 0.5 * delta
            if data.frame >= frame or not still_expected:
                received = True
                deadline = 0.0

    def publish(self, data):
        raise NotImplementedError

    def stop(self):
        self._active.clear()
        if not self._listening:
            return
        self._listening = False
        try:
            if self.actor.is_alive:
                self.actor.stop()
        except RuntimeError:
            pass

    def destroy(self):
        self.stop()
        if self.owned:
            try:
                if self.actor.is_alive:
                    self.actor.destroy()
            except RuntimeError:
                pass


class CameraSensor(BridgeSensor):
    """
    RGB cameras go out as H.264 RTSP when the node has rtsp.enable; sensor_msgs/Image is then only
    published with publish_image. Depth and semantic cameras always publish Image (H.264 would ruin them).
    """

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.optical_frame_id = self.frame_id + '/optical'
        self.type_id = self.actor.type_id
        self._camera_info = self._build_camera_info()
        self.rtsp = None
        if self.type_id.startswith('sensor.camera.rgb'):
            self.rtsp = self.node.create_rtsp_stream(self.sensor_id, self._camera_info.width,
                                                     self._camera_info.height, self._sensor_tick)
        self.image_pub = self.node.create_publisher(Image, self.topic + '/image', 10) \
            if self.rtsp is None or self.node.publish_image else None
        self.info_pub = self.node.create_bridge_publisher(CameraInfo, self.topic + '/camera_info', 10)

    def _build_camera_info(self):
        info = CameraInfo()
        info.width = int(self.actor.attributes['image_size_x'])
        info.height = int(self.actor.attributes['image_size_y'])
        info.distortion_model = 'plumb_bob'
        cx = info.width / 2.0
        cy = info.height / 2.0
        fx = info.width / (2.0 * math.tan(math.radians(float(self.actor.attributes['fov'])) / 2.0))
        fy = fx
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def static_transforms(self, seconds):
        tfs = super().static_transforms(seconds)
        optical = make_transform_stamped(self.frame_id, self.optical_frame_id, Transform(), seconds)
        optical.transform.rotation.w = float(_OPTICAL_QUAT[0])
        optical.transform.rotation.x = float(_OPTICAL_QUAT[1])
        optical.transform.rotation.y = float(_OPTICAL_QUAT[2])
        optical.transform.rotation.z = float(_OPTICAL_QUAT[3])
        tfs.append(optical)
        return tfs

    def publish(self, image):
        header = make_header(self.optical_frame_id, image.timestamp)
        self._camera_info.header = header
        self.info_pub.publish(self._camera_info)
        if self.rtsp is not None:
            self.rtsp.push(image.raw_data, header.stamp.sec, header.stamp.nanosec, image.frame)
        if self.image_pub is None:
            return
        msg = Image()
        msg.header = header
        msg.height = image.height
        msg.width = image.width
        msg.is_bigendian = 0

        if self.type_id.startswith('sensor.camera.depth'):
            bgra = np.frombuffer(image.raw_data, dtype=np.uint8).reshape(image.height, image.width, 4)
            bgra = bgra.astype(np.float32)
            depth = (bgra[:, :, 2] + bgra[:, :, 1] * 256.0 + bgra[:, :, 0] * 65536.0) \
                / 16777215.0 * 1000.0
            msg.encoding = '32FC1'
            msg.step = image.width * 4
            msg.data = array.array('B', depth.astype(np.float32).tobytes())
        else:
            if self.type_id.startswith('sensor.camera.semantic_segmentation'):
                image.convert(carla.ColorConverter.CityScapesPalette)
            msg.encoding = 'bgra8'
            msg.step = image.width * 4
            msg.data = array.array('B', bytes(image.raw_data))
        self.image_pub.publish(msg)

    def destroy(self):
        super().destroy()
        if self.rtsp is not None:
            self.rtsp.close()
            self.rtsp = None


class LidarSensor(BridgeSensor):

    _FIELDS = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
    ]

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.pub = self.node.create_bridge_publisher(PointCloud2, self.topic, 10)

    @staticmethod
    def _points(measurement):
        return np.frombuffer(measurement.raw_data, dtype=np.float32).reshape(-1, 4).copy()

    def publish(self, measurement):
        points = self._points(measurement)
        points[:, 1] *= -1.0

        msg = PointCloud2()
        msg.header = make_header(self.frame_id, measurement.timestamp)
        msg.height = 1
        msg.width = points.shape[0]
        msg.fields = self._FIELDS
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = 16 * points.shape[0]
        msg.is_dense = True
        msg.data = array.array('B', points.tobytes())
        self.pub.publish(msg)


def channel_groups(angles, tolerance=0.015):
    """
    Split elevation angles (deg) into ray_cast actors: (upper_fov, lower_fov, channels) each.

    ray_cast spreads its channels evenly between upper_fov and lower_fov, so runs of three or more
    angles on one arithmetic progression (each within `tolerance` of it) share one actor, and the
    remaining angles get a single-channel actor (which casts at upper_fov).
    """
    values = sorted(float(a) for a in angles)
    groups = []
    i = 0
    while i < len(values):
        end = i + 1
        if i + 1 < len(values):
            step = values[i + 1] - values[i]
            while end < len(values) and abs(values[end] - (values[i] + (end - i) * step)) <= tolerance:
                end += 1
        if end - i >= 3:
            run = values[i:end]
            groups.append((run[-1], run[0], end - i))
            i = end
        else:
            groups.append((values[i], values[i], 1))
            i += 1
    return sorted(groups, key=lambda g: -g[0])


class _MergedLidarMeasurement:

    def __init__(self, frame, timestamp, points):
        self.frame = frame
        self.timestamp = timestamp
        self.points = points


class CompositeLidarSensor(LidarSensor):
    """
    Several ray_cast actors at one mount (one per channel group) published as one PointCloud2.
    A frame is published once every actor has delivered it; frames some actor skipped are dropped.
    """

    def __init__(self, node, actors, sensor_id, parent_frame, topic_prefix, relative_transform, owned):
        super().__init__(node, actors[0], sensor_id, parent_frame, topic_prefix, relative_transform, owned)
        self.actors = list(actors)
        self._parts = {}
        self._parts_lock = threading.Lock()

    def start(self, direct_publish):
        self.direct_publish = direct_publish
        self._active.set()
        for index, actor in enumerate(self.actors):
            actor.listen(lambda data, index=index: self._on_part(index, data))
        self._listening = True

    def _on_part(self, index, data):
        if not self._active.is_set():
            return
        points = LidarSensor._points(data)
        with self._parts_lock:
            parts = self._parts.setdefault(data.frame, {})
            parts[index] = points
            if len(parts) < len(self.actors):
                return
            del self._parts[data.frame]
            for frame in [f for f in self._parts if f < data.frame]:
                del self._parts[frame]
        merged = np.concatenate([parts[i] for i in range(len(self.actors))])
        self._on_data(_MergedLidarMeasurement(data.frame, data.timestamp, merged))

    @staticmethod
    def _points(measurement):
        return measurement.points

    def stop(self):
        self._active.clear()
        if not self._listening:
            return
        self._listening = False
        for actor in self.actors:
            try:
                if actor.is_alive:
                    actor.stop()
            except RuntimeError:
                pass

    def destroy(self):
        self.stop()
        if not self.owned:
            return
        for actor in self.actors:
            try:
                if actor.is_alive:
                    actor.destroy()
            except RuntimeError:
                pass


class ImuSensor(BridgeSensor):

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.pub = self.node.create_bridge_publisher(Imu, self.topic, 10)

    def publish(self, measurement):
        msg = Imu()
        msg.header = make_header(self.frame_id, measurement.timestamp)
        msg.angular_velocity.x = -measurement.gyroscope.x
        msg.angular_velocity.y = measurement.gyroscope.y
        msg.angular_velocity.z = -measurement.gyroscope.z
        msg.linear_acceleration.x = measurement.accelerometer.x
        msg.linear_acceleration.y = -measurement.accelerometer.y
        msg.linear_acceleration.z = measurement.accelerometer.z
        roll, pitch, yaw = trans.carla_rotation_to_RPY(measurement.transform.rotation)
        quat = euler2quat(roll, pitch, yaw)
        msg.orientation.w = float(quat[0])
        msg.orientation.x = float(quat[1])
        msg.orientation.y = float(quat[2])
        msg.orientation.z = float(quat[3])
        self.pub.publish(msg)


class GnssSensor(BridgeSensor):

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.pub = self.node.create_bridge_publisher(NavSatFix, self.topic, 10)
        self._fix_lock = threading.Lock()
        self._latest_fix = None
        # OpenDRIVE geoReference: when set, lat/lon/alt are recomputed from the sensor transform
        # (CARLA server GNSS can omit the OpenDRIVE y negation on UTM maps).
        self.geo_reference = None

    @property
    def latest_fix(self):
        """(latitude, longitude, altitude, timestamp) of the last measurement, or None."""
        with self._fix_lock:
            return self._latest_fix

    def publish(self, measurement):
        if self.geo_reference is not None:
            loc = measurement.transform.location
            latitude, longitude, altitude = self.geo_reference.geolocation(loc.x, loc.y, loc.z)
        else:
            latitude, longitude, altitude = measurement.latitude, measurement.longitude, measurement.altitude
        with self._fix_lock:
            self._latest_fix = (latitude, longitude, altitude, measurement.timestamp)
        msg = NavSatFix()
        msg.header = make_header(self.frame_id, measurement.timestamp)
        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = latitude
        msg.longitude = longitude
        msg.altitude = altitude
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.pub.publish(msg)


_SENSOR_CLASSES = [
    ('sensor.camera.rgb', CameraSensor),
    ('sensor.camera.depth', CameraSensor),
    ('sensor.camera.semantic_segmentation', CameraSensor),
    ('sensor.lidar.ray_cast_semantic', None),
    ('sensor.lidar.ray_cast', LidarSensor),
    ('sensor.other.imu', ImuSensor),
    ('sensor.other.gnss', GnssSensor),
]


def sensor_class(type_id):
    for prefix, cls in _SENSOR_CLASSES:
        if type_id.startswith(prefix):
            return cls
    return None


def create_sensor(node, actor, sensor_id, parent_frame, topic_prefix, relative_transform, owned):
    """Return a BridgeSensor for the CARLA sensor actor, or None if the type is not supported."""
    cls = sensor_class(actor.type_id)
    if cls is None:
        return None
    return cls(node, actor, sensor_id, parent_frame, topic_prefix, relative_transform, owned)


def relative_ros_transform(parent_carla_transform, child_carla_transform):
    """Transform of child relative to parent (both carla.Transform in world), as ROS Transform."""
    parent = trans.ros_pose_to_transform_matrix(trans.carla_transform_to_ros_pose(parent_carla_transform))
    child = trans.ros_pose_to_transform_matrix(trans.carla_transform_to_ros_pose(child_carla_transform))
    pose = trans.transform_matrix_to_ros_pose(np.linalg.inv(parent) @ child)
    ros_tf = Transform()
    ros_tf.translation.x = float(pose.position.x)
    ros_tf.translation.y = float(pose.position.y)
    ros_tf.translation.z = float(pose.position.z)
    ros_tf.rotation.w = float(pose.orientation.w)
    ros_tf.rotation.x = float(pose.orientation.x)
    ros_tf.rotation.y = float(pose.orientation.y)
    ros_tf.rotation.z = float(pose.orientation.z)
    return ros_tf
