"""
Remote side of network:=wired_rtsp_broadcast: republish a CARLA bridge on this PC's DDS without DDS between hosts.

  rtsp://<rtsp_host>:<rtsp_port>/<path_prefix>/<camera>  ->  /carla/<role>/<camera>/image/compressed (JPEG)
  TCP sensor mux <mux_host>:<mux_port> (small)            ->  IMU, GNSS, CameraInfo, /tf, /clock, ...
  TCP sensor mux <mux_host>:<mux_lidar_port> (lidar)      ->  PointCloud2 (raw or CompressedPointCloud2 decoded)
  control_topic (local DDS)                               ->  small mux -> bridge vehicle_control_cmd

The CompressedImage stamp is the CARLA simulation stamp from the H.264 SEI (h264_sei), so it matches the
LiDAR and TF of the same frame. No carla import: runs on a PC without the CARLA client.
"""

import array
import threading

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message

from carla_msgs.msg import CarlaEgoVehicleControl
from builtin_interfaces.msg import Time
from sensor_msgs.msg import CompressedImage

from kiapi_carla_bridge.carla_010.bridge import h264_sei, sensor_mux
from kiapi_carla_bridge.carla_010.bridge.rtsp_publisher import (PTS_BASE, RECEIVE_ELEMENTS, PipelineWatch, gst,
                                                                missing_elements, new_buffer, stream_url)
from kiapi_carla_bridge.modes import to_bool


class CameraStream:
    """One RTSP path -> H.264 access units -> JPEG -> CompressedImage with the SEI stamp."""

    def __init__(self, node, name, url, topic, frame_id, jpeg_quality):
        Gst = gst()
        self.node = node
        self.name = name
        self.frame_id = frame_id
        self.pub = node.create_publisher(CompressedImage, topic, 10)
        self._lock = threading.Lock()
        self._stamps = {}
        self._pts = PTS_BASE
        self._synced = False
        self._receive = Gst.parse_launch(
            'rtspsrc location={} protocols=tcp latency=0 '
            '! rtph264depay ! h264parse '
            '! video/x-h264,stream-format=byte-stream,alignment=au '
            '! appsink name=sink emit-signals=true sync=false max-buffers=8'.format(url))
        # Every access unit goes to the decoder (the reference chain must stay intact); only the
        # stamped frames are published.
        self._decode = Gst.parse_launch(
            'appsrc name=src is-live=true format=time do-timestamp=false leaky-type=downstream '
            'max-buffers=8 caps=video/x-h264,stream-format=byte-stream,alignment=au '
            '! h264parse ! avdec_h264 max-threads=1 ! videoconvert '
            '! jpegenc quality={} '
            '! appsink name=sink emit-signals=true sync=false max-buffers=8'.format(int(jpeg_quality)))
        self._decode_src = self._decode.get_by_name('src')
        self._receive.get_by_name('sink').connect('new-sample', self._on_access_unit)
        self._decode.get_by_name('sink').connect('new-sample', self._on_jpeg)
        log = node.get_logger()
        self._receive_watch = PipelineWatch(self._receive, '{} <- {}'.format(name, url), log,
                                            on_restart=self._resync)
        self._decode_watch = PipelineWatch(self._decode, name + ' decoder', log, on_restart=self._resync)
        self._receive_watch.start()
        self._decode_watch.start()

    def _resync(self):
        with self._lock:
            self._synced = False

    @staticmethod
    def _sample_bytes(sink):
        Gst = gst()
        sample = sink.emit('pull-sample')
        if sample is None:
            return None, None
        buf = sample.get_buffer()
        ok, info = buf.map(Gst.MapFlags.READ)
        if not ok:
            return None, None
        try:
            return bytes(info.data), buf.pts
        finally:
            buf.unmap(info)

    def _on_access_unit(self, sink):
        Gst = gst()
        au, _ = self._sample_bytes(sink)
        if au is None:
            return Gst.FlowReturn.OK
        with self._lock:
            if not self._synced:
                if not h264_sei.has_idr(au):
                    return Gst.FlowReturn.OK
                self._synced = True
            self._pts += 1000000
            pts = self._pts
            stamp = h264_sei.parse(au)
            if stamp is not None:
                self._stamps[pts] = stamp
        buf = new_buffer(au)
        buf.pts = pts
        buf.dts = pts
        self._decode_src.emit('push-buffer', buf)
        return Gst.FlowReturn.OK

    def _on_jpeg(self, sink):
        Gst = gst()
        jpeg, pts = self._sample_bytes(sink)
        if jpeg is None:
            return Gst.FlowReturn.OK
        with self._lock:
            stamp = self._stamps.pop(pts, None)
            for old in [p for p in self._stamps if p < pts]:
                del self._stamps[old]
        if stamp is None:
            return Gst.FlowReturn.OK
        msg = CompressedImage()
        msg.header.stamp = Time(sec=stamp[0], nanosec=stamp[1])
        msg.header.frame_id = self.frame_id
        msg.format = 'bgr8; jpeg compressed bgr8'
        msg.data = array.array('B', jpeg)
        self.pub.publish(msg)
        return Gst.FlowReturn.OK

    def close(self):
        self._receive_watch.stop()
        self._decode_watch.stop()


class RtspStreamNode(Node):

    def __init__(self):
        super().__init__('carla_rtsp_stream')
        self.rtsp_host = str(self.declare_parameter('rtsp_host', '127.0.0.1').value)
        self.rtsp_port = int(self.declare_parameter('rtsp_port', 8554).value)
        self.path_prefix = str(self.declare_parameter('path_prefix', 'carla').value)
        self.mux_enable = to_bool(self.declare_parameter('mux_enable', True).value)
        self.mux_mode = str(self.declare_parameter('mux_mode', 'connect').value or 'connect').strip().lower()
        self.mux_bind = str(self.declare_parameter('mux_bind', '0.0.0.0').value)
        self.mux_host = str(self.declare_parameter('mux_host', '127.0.0.1').value)
        self.mux_port = int(self.declare_parameter('mux_port', 8555).value)
        self.mux_lidar_port = int(self.declare_parameter('mux_lidar_port', 8556).value)
        self.role_name = str(self.declare_parameter('role_name', 'ego_vehicle').value)
        self.cameras = [str(c) for c in self.declare_parameter('cameras', ['rgb_front']).value]
        self.jpeg_quality = int(self.declare_parameter('jpeg_quality', 80).value)
        self.control_topic = str(self.declare_parameter(
            'control_topic', '/carla/{}/vehicle_control_cmd'.format(self.role_name)).value)
        self.streams = []
        self.mux = None
        self._pubs = {}
        self._pubs_lock = threading.Lock()

    def setup(self):
        log = self.get_logger()
        if self.cameras:
            missing = missing_elements(RECEIVE_ELEMENTS)
            if missing:
                raise RuntimeError('GStreamer elements missing: {} (install gstreamer1.0-plugins-base/good/'
                                   'bad, gstreamer1.0-libav, python3-gi)'.format(', '.join(missing)))
        prefix = '/carla/' + self.role_name
        for name in self.cameras:
            url = stream_url(self.rtsp_host, self.rtsp_port, self.path_prefix, name)
            topic = '{}/{}/image/compressed'.format(prefix, name)
            frame_id = '{}/{}/optical'.format(self.role_name, name)
            self.streams.append(CameraStream(self, name, url, topic, frame_id, self.jpeg_quality))
            log.info('camera {}: {} -> {}'.format(name, url, topic))
        if self.mux_enable:
            if self.mux_port == self.mux_lidar_port:
                raise ValueError('mux_port and mux_lidar_port are both {}'.format(self.mux_port))
            if self.mux_mode not in ('listen', 'connect'):
                raise ValueError("mux_mode must be 'listen' or 'connect', got {!r}".format(self.mux_mode))
            if self.mux_mode == 'connect' and not str(self.mux_host or '').strip():
                raise ValueError('mux_mode connect needs mux_host')
            self.mux = sensor_mux.DualMuxClient(
                self.mux_host, self.mux_port, self.mux_lidar_port, log, self._on_mux_frame,
                mode=self.mux_mode, bind=self.mux_bind)
            self.mux.start()
            if self.mux_mode == 'listen':
                log.info('sensor mux mode=listen bind={} small=:{} lidar=:{}'.format(
                    self.mux_bind, self.mux_port, self.mux_lidar_port))
            else:
                log.info('sensor mux mode=connect {}:{} (small) + {}:{} (lidar)'.format(
                    self.mux_host, self.mux_port, self.mux_host, self.mux_lidar_port))
            if self.control_topic:
                self.create_subscription(CarlaEgoVehicleControl, self.control_topic, self._on_control, 10)
                log.info('{} -> sensor mux small uplink'.format(self.control_topic))

    def _publisher(self, type_str, topic, latched):
        with self._pubs_lock:
            pub = self._pubs.get(topic)
            if pub is None:
                msg_type = get_message(type_str)
                qos = sensor_mux.LATCHED_QOS if latched else (100 if topic == '/tf' else 10)
                pub = self.create_publisher(msg_type, topic, qos)
                self._pubs[topic] = pub
                self.get_logger().info('sensor mux -> {} ({})'.format(topic, type_str))
            return pub

    def _on_mux_frame(self, type_str, topic, latched, payload):
        try:
            if sensor_mux.is_lidar_type(type_str) and type_str != sensor_mux.POINTCLOUD2_TYPE:
                from kiapi_carla_bridge.carla_010.bridge import point_cloud_codec
                type_str, payload = point_cloud_codec.decode_mux_payload(type_str, payload)
            self._publisher(type_str, topic, latched).publish(payload)
        except (AttributeError, ModuleNotFoundError, RuntimeError, ValueError) as e:
            self.get_logger().warn('sensor mux: {} on {}: {}'.format(type_str, topic, e),
                                   throttle_duration_sec=10.0)

    def _on_control(self, msg):
        # The bridge takes uplink control only on its own vehicle_control_cmd topic.
        self.mux.send(sensor_mux.type_name(CarlaEgoVehicleControl),
                      '/carla/{}/vehicle_control_cmd'.format(self.role_name), serialize_message(msg))

    def destroy(self):
        for stream in self.streams:
            stream.close()
        self.streams = []
        if self.mux is not None:
            self.mux.stop()


def main(args=None):
    rclpy.init(args=args)
    node = RtspStreamNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        node.setup()
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:  # pylint: disable=broad-except
        node.get_logger().fatal('{}'.format(e))
    finally:
        node.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
