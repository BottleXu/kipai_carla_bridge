import socket
import threading
import time

import pytest

pytest.importorskip('rclpy')

from carla_msgs.msg import CarlaEgoVehicleControl  # noqa: E402
from rclpy.serialization import deserialize_message, serialize_message  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from kiapi_carla_bridge.carla_010.bridge import sensor_mux  # noqa: E402


class _Log:

    def info(self, *args, **kwargs):
        pass

    warn = info


def _free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def _wait(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def test_frame_round_trip():
    msg = Imu()
    msg.header.frame_id = 'ego_vehicle/imu'
    msg.linear_acceleration.z = 9.81
    frame = sensor_mux.encode_frame(sensor_mux.type_name(Imu), '/carla/ego_vehicle/imu', serialize_message(msg),
                                    latched=True)
    type_str, topic, latched, payload = sensor_mux.decode_frame(frame[4:])
    assert (type_str, topic, latched) == ('sensor_msgs/msg/Imu', '/carla/ego_vehicle/imu', True)
    assert deserialize_message(payload, Imu).linear_acceleration.z == 9.81


def test_is_local_host():
    assert sensor_mux.is_local_host('127.0.0.1')
    assert sensor_mux.is_local_host('localhost')
    assert not sensor_mux.is_local_host('192.0.2.1')  # TEST-NET-1, never local


def test_latched_downlink_and_control_uplink():
    port = _free_port()
    server = sensor_mux.MuxServer('127.0.0.1', port, _Log())
    controls = []
    server.subscribe('/carla/ego_vehicle/vehicle_control_cmd', CarlaEgoVehicleControl, controls.append)
    server.start()
    static = TFMessage()
    server.send(sensor_mux.type_name(TFMessage), '/tf_static', serialize_message(static), latched=True)

    frames = []
    lock = threading.Lock()

    def on_frame(*frame):
        with lock:
            frames.append(frame)

    client = sensor_mux.MuxClient('127.0.0.1', port, _Log(), on_frame, retry_seconds=0.1)
    client.start()
    try:
        assert _wait(lambda: frames), 'latched /tf_static not re-sent to the new client'
        assert frames[0][1] == '/tf_static' and frames[0][2]

        assert _wait(server.has_clients)
        server.send(sensor_mux.type_name(Imu), '/carla/ego_vehicle/imu', serialize_message(Imu()))
        assert _wait(lambda: len(frames) == 2)
        assert frames[1][:3] == ('sensor_msgs/msg/Imu', '/carla/ego_vehicle/imu', False)

        cmd = CarlaEgoVehicleControl(throttle=0.4, steer=-0.2)
        assert client.send(sensor_mux.type_name(CarlaEgoVehicleControl), '/carla/ego_vehicle/vehicle_control_cmd',
                           serialize_message(cmd))
        assert _wait(lambda: controls)
        assert controls[0].throttle == pytest.approx(0.4) and controls[0].steer == pytest.approx(-0.2)
    finally:
        client.stop()
        server.stop()


def test_client_reconnects():
    port = _free_port()
    frames = []
    client = sensor_mux.MuxClient('127.0.0.1', port, _Log(), lambda *f: frames.append(f), retry_seconds=0.1)
    client.start()
    try:
        time.sleep(0.3)  # no server yet
        for _ in range(2):
            server = sensor_mux.MuxServer('127.0.0.1', port, _Log())
            server.start()
            assert _wait(server.has_clients)
            count = len(frames)
            server.send('sensor_msgs/msg/Imu', '/imu', serialize_message(Imu()))
            assert _wait(lambda: len(frames) == count + 1)
            server.stop()
    finally:
        client.stop()


def test_slow_client_drops_oldest():
    port = _free_port()
    server = sensor_mux.MuxServer('127.0.0.1', port, _Log(), max_queue_bytes=1024)
    server.start()
    sock = socket.create_connection(('127.0.0.1', port))
    try:
        assert _wait(server.has_clients)
        for i in range(2000):
            # Distinct topics so coalesce cannot collapse the queue to one frame.
            server.send('sensor_msgs/msg/Imu', '/imu/{}'.format(i), b'\x00' * 4096)
        with server._lock:
            link = server._clients[0]
        assert link._bytes <= 1024 + 4200
    finally:
        sock.close()
        server.stop()


def test_coalesce_keeps_latest_per_topic():
    port = _free_port()
    server = sensor_mux.MuxServer('127.0.0.1', port, _Log(), max_queue_bytes=64 * 1024 * 1024)
    server.start()
    sock = socket.create_connection(('127.0.0.1', port))
    try:
        assert _wait(server.has_clients)
        with server._lock:
            link = server._clients[0]
        # Pause the send loop by not reading; fill with many lidar + one gnss.
        for i in range(50):
            server.send('sensor_msgs/msg/PointCloud2', '/lidar', b'L' + bytes([i & 255]) + b'\x00' * 100)
        server.send('sensor_msgs/msg/NavSatFix', '/gnss', b'G')
        with link._cond:
            topics = [topic for topic, _ in list(link._hi) + list(link._lo)]
        assert topics.count('/lidar') == 1
        assert topics.count('/gnss') == 1
        assert '/lidar' in topics and '/gnss' in topics
    finally:
        sock.close()
        server.stop()


def test_priority_queue_sends_small_before_lidar():
    port = _free_port()
    server = sensor_mux.MuxServer('127.0.0.1', port, _Log(), max_queue_bytes=64 * 1024 * 1024)
    server.start()
    sock = socket.create_connection(('127.0.0.1', port))
    try:
        assert _wait(server.has_clients)
        with server._lock:
            link = server._clients[0]
        # Block the send loop with a huge lidar frame already at the head of _lo, then enqueue clock.
        big = b'\x00' * (128 * 1024)
        server.send('sensor_msgs/msg/PointCloud2', '/lidar', big)
        server.send('rosgraph_msgs/msg/Clock', '/clock', b'C')
        with link._cond:
            assert link._hi and link._lo
            assert link._hi[0][0] == '/clock'
            assert link._lo[0][0] == '/lidar'
    finally:
        sock.close()
        server.stop()
