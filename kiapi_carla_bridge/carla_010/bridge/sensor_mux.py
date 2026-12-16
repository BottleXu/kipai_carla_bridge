"""
TCP sensor mux: ROS messages of the bridge to a remote PC over TCP, without DDS between hosts.

Frame (big endian), in both directions:
  uint32 length of the rest | uint8 version | uint8 flags (bit 0: latched)
  uint16 type length | type, e.g. 'sensor_msgs/msg/PointCloud2'
  uint16 topic length | topic
  payload: the message serialized as ROS 2 CDR (rclpy.serialization)

DualMuxServer / DualMuxClient use two ports: small (clock/tf/imu/gnss/odom/control) and lidar
(PointCloud2 or CompressedPointCloud2). Cameras stay on RTSP. Latched frames (/tf_static) are kept
and sent first to every new small-channel client. Downlink queues keep only the latest frame per
non-latched topic, and still drop from the head when over max_queue_bytes. On a single channel,
small frames use a high-priority queue. The tick never waits on the network.

TCP direction is independent of frame roles: MuxServer (producer) defaults to listen but can
connect out (mode='connect', host=...); MuxClient (consumer) defaults to connect but can listen
(mode='listen', bind=...). No carla import: used by the remote node too.
"""

import collections
import socket
import struct
import threading
import time

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message

VERSION = 1
FLAG_LATCHED = 0x01
_HEAD = struct.Struct('>BBH')
_LEN = struct.Struct('>I')
_U16 = struct.Struct('>H')
_MAX_FRAME = 256 * 1024 * 1024
# Frames at or under this size go to the high-priority send queue (clock/tf/odom/status/imu/gnss).
_PRIORITY_MAX_BYTES = 64 * 1024

POINTCLOUD2_TYPE = 'sensor_msgs/msg/PointCloud2'
COMPRESSED_POINTCLOUD2_TYPE = 'point_cloud_interfaces/msg/CompressedPointCloud2'

LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)


def is_lidar_type(type_str):
    """True for PointCloud2 and CompressedPointCloud2 mux frames (lidar TCP channel)."""
    return type_str in (POINTCLOUD2_TYPE, COMPRESSED_POINTCLOUD2_TYPE) or type_str.endswith(
        '/PointCloud2') or type_str.endswith('/CompressedPointCloud2')


def is_local_host(host):
    """True if every address of host is loopback or bound to an interface of this machine."""
    try:
        infos = socket.getaddrinfo(host, None, proto=socket.IPPROTO_TCP)
    except socket.gaierror:
        return False
    for family, _, _, _, address in infos:
        ip = address[0]
        if ip.startswith('127.') or ip == '::1':
            continue
        try:
            with socket.socket(family, socket.SOCK_STREAM) as probe:
                probe.bind((ip, 0) if family == socket.AF_INET else (ip, 0, 0, address[3]))
        except OSError:
            return False
    return bool(infos)


def type_name(msg_type):
    """'sensor_msgs/msg/PointCloud2' for sensor_msgs.msg.PointCloud2."""
    return '{}/msg/{}'.format(msg_type.__module__.split('.')[0], msg_type.__name__)


def encode_frame(type_str, topic, payload, latched=False):
    t = type_str.encode()
    p = topic.encode()
    body = _HEAD.pack(VERSION, FLAG_LATCHED if latched else 0, len(t)) + t + _U16.pack(len(p)) + p
    return _LEN.pack(len(body) + len(payload)) + body + bytes(payload)


def decode_frame(body):
    """(type, topic, latched, payload) from a frame without its length prefix."""
    version, flags, tlen = _HEAD.unpack_from(body, 0)
    if version != VERSION:
        raise ValueError('mux frame version {} (expected {})'.format(version, VERSION))
    i = _HEAD.size
    type_str = body[i:i + tlen].decode()
    i += tlen
    (plen,) = _U16.unpack_from(body, i)
    i += _U16.size
    topic = body[i:i + plen].decode()
    i += plen
    return type_str, topic, bool(flags & FLAG_LATCHED), body[i:]


def _recv_exact(sock, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(min(n - len(buf), 1 << 20))
        if not chunk:
            raise ConnectionError('connection closed')
        buf.extend(chunk)
    return bytes(buf)


def read_frame(sock):
    (length,) = _LEN.unpack(_recv_exact(sock, _LEN.size))
    if length > _MAX_FRAME:
        raise ValueError('mux frame of {} bytes'.format(length))
    return decode_frame(_recv_exact(sock, length))


def _tune(sock):
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    # LiDAR PointCloud2 is ~3 MB/frame; large buffers reduce stall under bursty publish.
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 32 * 1024 * 1024)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 32 * 1024 * 1024)


class _Throttle:

    def __init__(self, seconds=10.0):
        self.seconds = seconds
        self._last = 0.0

    def ready(self):
        now = time.monotonic()
        if now - self._last > self.seconds:
            self._last = now
            return True
        return False


def _is_priority_frame(frame):
    """True for small frames that Autoware rate-monitors (clock/tf/odom/…) must not wait behind LiDAR."""
    return len(frame) <= _PRIORITY_MAX_BYTES


class _ClientLink:
    """One accepted connection: a bounded send queue and a reader for uplink frames."""

    def __init__(self, server, sock, address):
        self.server = server
        self.sock = sock
        self.address = address
        # (topic, frame) — non-latched topics replace an older queued frame for the same topic.
        # _hi: clock/tf/odom/… ; _lo: PointCloud2 and other large payloads.
        self._hi = collections.deque()
        self._lo = collections.deque()
        self._bytes = 0
        self._cond = threading.Condition()
        self._closed = False
        self._drop_log = _Throttle()
        threading.Thread(target=self._send_loop, daemon=True).start()
        threading.Thread(target=self._recv_loop, daemon=True).start()

    def _queues(self):
        return (self._hi, self._lo)

    def enqueue(self, topic, frame, latched=False):
        with self._cond:
            if self._closed:
                return
            dropped = 0
            if not latched:
                for queue in self._queues():
                    kept = collections.deque()
                    for queued_topic, queued_frame in queue:
                        if queued_topic == topic:
                            self._bytes -= len(queued_frame)
                            dropped += 1
                        else:
                            kept.append((queued_topic, queued_frame))
                    queue.clear()
                    queue.extend(kept)
            target = self._hi if _is_priority_frame(frame) else self._lo
            target.append((topic, frame))
            self._bytes += len(frame)
            # Prefer dropping bulky low-priority frames when over budget.
            while self._bytes > self.server.max_queue_bytes and (self._lo or len(self._hi) > 1):
                queue = self._lo if self._lo else self._hi
                _, old = queue.popleft()
                self._bytes -= len(old)
                dropped += 1
            self._cond.notify()
        if dropped and self._drop_log.ready():
            self.server.logger.warn('mux {}: client too slow, dropped {} frame(s)'.format(
                self.address[0], dropped))

    def _send_loop(self):
        try:
            while True:
                with self._cond:
                    while not self._hi and not self._lo and not self._closed:
                        self._cond.wait()
                    if self._closed:
                        return
                    queue = self._hi if self._hi else self._lo
                    _, frame = queue.popleft()
                    self._bytes -= len(frame)
                self.sock.sendall(frame)
        except OSError:
            pass
        finally:
            self.close()

    def _recv_loop(self):
        try:
            while True:
                self.server.dispatch(*read_frame(self.sock))
        except (OSError, ConnectionError, ValueError, struct.error):
            pass
        finally:
            self.close()

    def close(self):
        with self._cond:
            if self._closed:
                return
            self._closed = True
            self._hi.clear()
            self._lo.clear()
            self._cond.notify_all()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()
        self.server.remove(self)


def _normalize_mux_mode(mode):
    value = str(mode or 'listen').strip().lower()
    if value not in ('listen', 'connect'):
        raise ValueError("mux mode must be 'listen' or 'connect', got {!r}".format(mode))
    return value


class MuxServer:
    """Producer: downlink send + uplink subscribe. mode=listen (default) or connect to host."""

    def __init__(self, bind, port, logger, max_queue_bytes=64 * 1024 * 1024, name='',
                 mode='listen', host='', retry_seconds=2.0):
        self.bind = bind
        self.port = int(port)
        self.logger = logger
        self.max_queue_bytes = max_queue_bytes
        self.name = name or 'mux'
        self.mode = _normalize_mux_mode(mode)
        self.host = str(host or '').strip()
        self.retry_seconds = float(retry_seconds)
        if self.mode == 'connect' and not self.host:
            raise ValueError('mux mode connect needs host')
        self._lock = threading.Lock()
        self._clients = []
        self._latched = {}
        self._handlers = {}
        self._sock = None
        self._stop = threading.Event()
        self._fail_log = _Throttle()

    def start(self):
        if self.mode == 'connect':
            threading.Thread(target=self._connect_loop, daemon=True).start()
            self.logger.info('sensor mux[{}] connecting to {}:{}'.format(self.name, self.host, self.port))
            return
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((self.bind, self.port))
        self._sock.listen(8)
        threading.Thread(target=self._accept_loop, daemon=True).start()
        self.logger.info('sensor mux[{}] listening on {}:{}'.format(self.name, self.bind, self.port))

    def _attach(self, sock, address):
        _tune(sock)
        link = _ClientLink(self, sock, address)
        with self._lock:
            self._clients.append(link)
            latched = list(self._latched.items())
        for topic, frame in latched:
            link.enqueue(topic, frame, latched=True)
        self.logger.info('sensor mux[{}]: client {}:{} connected'.format(self.name, *address[:2]))

    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                sock, address = self._sock.accept()
            except OSError:
                return
            self._attach(sock, address)

    def _connect_loop(self):
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self.host, self.port), timeout=5.0)
                sock.settimeout(None)
            except OSError as e:
                if self._fail_log.ready():
                    self.logger.warn('sensor mux[{}] {}:{}: {}; retrying every {:.0f}s'.format(
                        self.name, self.host, self.port, e, self.retry_seconds))
                self._stop.wait(self.retry_seconds)
                continue
            address = sock.getpeername()
            self._attach(sock, address)
            # Wait until this outbound link drops, then reconnect.
            while not self._stop.is_set():
                with self._lock:
                    alive = any(link.address == address and not link._closed for link in self._clients)
                if not alive:
                    break
                self._stop.wait(0.2)
            if not self._stop.is_set():
                self._stop.wait(self.retry_seconds)

    def remove(self, link):
        with self._lock:
            if link not in self._clients:
                return
            self._clients.remove(link)
        self.logger.info('sensor mux[{}]: client {}:{} disconnected'.format(self.name, *link.address[:2]))

    def has_clients(self):
        with self._lock:
            return bool(self._clients)

    def send(self, type_str, topic, payload, latched=False):
        frame = encode_frame(type_str, topic, payload, latched)
        with self._lock:
            if latched:
                self._latched[topic] = frame
            clients = list(self._clients)
        for link in clients:
            link.enqueue(topic, frame, latched=latched)

    def subscribe(self, topic, msg_type, callback):
        """Call callback(msg) for uplink frames on topic (e.g. vehicle_control_cmd from the remote PC)."""
        self._handlers[topic] = (msg_type, callback)

    def dispatch(self, type_str, topic, latched, payload):
        handler = self._handlers.get(topic)
        if handler is None:
            return
        msg_type, callback = handler
        if type_str != type_name(msg_type):
            self.logger.warn('sensor mux: {} on {} (expected {})'.format(type_str, topic, type_name(msg_type)),
                             throttle_duration_sec=10.0)
            return
        callback(deserialize_message(payload, msg_type))

    def stop(self):
        self._stop.set()
        if self._sock is not None:
            # close() alone leaves the socket listening while the accept thread is blocked in it.
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self._sock.close()
        with self._lock:
            clients = list(self._clients)
        for link in clients:
            link.close()


class RoutedPublisher:
    """Publisher to local DDS (if local_dds) and to the mux clients (if a mux is given)."""

    def __init__(self, node, msg_type, topic, qos=10, latched=False, mux=None, local_dds=True,
                 lidar_transport='raw'):
        self.topic = topic
        self.latched = latched
        self.mux = mux
        self.lidar_transport = str(lidar_transport or 'raw')
        self._msg_type = msg_type
        self._type_str = type_name(msg_type)
        self._is_pointcloud = msg_type.__name__ == 'PointCloud2'
        self._pub = node.create_publisher(msg_type, topic, LATCHED_QOS if latched else qos) \
            if local_dds else None

    def publish(self, msg):
        if self._pub is not None:
            self._pub.publish(msg)
        if self.mux is None or not (self.latched or self.mux.has_clients()):
            return
        if self._is_pointcloud and self.lidar_transport != 'raw':
            from kiapi_carla_bridge.carla_010.bridge import point_cloud_codec
            mux_type, payload = point_cloud_codec.encode(self.lidar_transport, msg)
            self.mux.send(mux_type, self.topic, payload, self.latched)
            return
        self.mux.send(self._type_str, self.topic, serialize_message(msg), self.latched)


class MuxClient:
    """Consumer: downlink on_frame + uplink send. mode=connect (default) or listen on bind."""

    def __init__(self, host, port, logger, on_frame, retry_seconds=2.0, max_pending=64,
                 mode='connect', bind='0.0.0.0'):
        self.host = host
        self.port = int(port)
        self.logger = logger
        self.on_frame = on_frame
        self.retry_seconds = retry_seconds
        self.max_pending = max_pending
        self.mode = _normalize_mux_mode(mode)
        if self.mode == 'connect' and not str(host or '').strip():
            raise ValueError('mux mode connect needs host')
        self.bind = str(bind or '0.0.0.0')
        self._sock = None
        self._listen_sock = None
        self._send_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._pub_thread = threading.Thread(target=self._publish_loop, daemon=True)
        self._fail_log = _Throttle()
        self._pending = collections.OrderedDict()  # topic -> (type_str, topic, latched, payload)
        self._pending_cond = threading.Condition()
        self._pending_drops = 0

    def start(self):
        self._pub_thread.start()
        self._thread.start()

    def _enqueue_downlink(self, type_str, topic, latched, payload):
        with self._pending_cond:
            if topic in self._pending and not latched:
                self._pending_drops += 1
            elif len(self._pending) >= self.max_pending and not latched:
                # Drop the oldest non-latched entry to make room.
                for key, (_, _, was_latched, _) in list(self._pending.items()):
                    if not was_latched:
                        del self._pending[key]
                        self._pending_drops += 1
                        break
            self._pending[topic] = (type_str, topic, latched, payload)
            self._pending.move_to_end(topic)
            self._pending_cond.notify()

    def _publish_loop(self):
        while not self._stop.is_set():
            with self._pending_cond:
                while not self._pending and not self._stop.is_set():
                    self._pending_cond.wait(timeout=0.5)
                if self._stop.is_set():
                    return
                _, frame = self._pending.popitem(last=False)
            try:
                self.on_frame(*frame)
            except Exception as e:  # pylint: disable=broad-except
                self.logger.warn('sensor mux on_frame: {}'.format(e), throttle_duration_sec=10.0)

    def _serve_sock(self, sock, peer):
        self.logger.info('sensor mux: linked with {}:{}'.format(*peer[:2]))
        with self._send_lock:
            self._sock = sock
        try:
            while not self._stop.is_set():
                self._enqueue_downlink(*read_frame(sock))
        except (OSError, ConnectionError, ValueError, struct.error) as e:
            if not self._stop.is_set():
                self.logger.warn('sensor mux: disconnected ({})'.format(e))
        finally:
            with self._send_lock:
                self._sock = None
            sock.close()

    def _run_connect(self):
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self.host, self.port), timeout=5.0)
                sock.settimeout(None)
                _tune(sock)
            except OSError as e:
                if self._fail_log.ready():
                    self.logger.warn('sensor mux {}:{}: {}; retrying every {:.0f}s'.format(
                        self.host, self.port, e, self.retry_seconds))
                self._stop.wait(self.retry_seconds)
                continue
            self._serve_sock(sock, (self.host, self.port))
            self._stop.wait(self.retry_seconds)

    def _run_listen(self):
        self._listen_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listen_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listen_sock.bind((self.bind, self.port))
        self._listen_sock.listen(1)
        self.logger.info('sensor mux listening on {}:{}'.format(self.bind, self.port))
        while not self._stop.is_set():
            try:
                sock, address = self._listen_sock.accept()
            except OSError:
                return
            _tune(sock)
            self._serve_sock(sock, address)

    def _run(self):
        if self.mode == 'listen':
            self._run_listen()
        else:
            self._run_connect()

    def send(self, type_str, topic, payload):
        """Uplink one frame; dropped while disconnected."""
        frame = encode_frame(type_str, topic, payload)
        with self._send_lock:
            if self._sock is None:
                return False
            try:
                self._sock.sendall(frame)
                return True
            except OSError:
                return False

    def stop(self):
        self._stop.set()
        with self._pending_cond:
            self._pending_cond.notify_all()
        if self._listen_sock is not None:
            try:
                self._listen_sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                self._listen_sock.close()
            except OSError:
                pass
        with self._send_lock:
            sock = self._sock
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        if self._thread.is_alive():
            self._thread.join(2.0)
        if self._pub_thread.is_alive():
            self._pub_thread.join(2.0)


class DualMuxServer:
    """Two MuxServers: small (everything except LiDAR) and lidar (PointCloud2 / compressed)."""

    def __init__(self, bind, small_port, lidar_port, logger, max_queue_bytes=64 * 1024 * 1024,
                 mode='listen', host='', retry_seconds=2.0):
        self.small = MuxServer(bind, small_port, logger, max_queue_bytes=max_queue_bytes, name='small',
                               mode=mode, host=host, retry_seconds=retry_seconds)
        self.lidar = MuxServer(bind, lidar_port, logger, max_queue_bytes=max_queue_bytes, name='lidar',
                               mode=mode, host=host, retry_seconds=retry_seconds)

    def start(self):
        self.small.start()
        self.lidar.start()

    def stop(self):
        self.small.stop()
        self.lidar.stop()

    def has_clients(self):
        return self.small.has_clients() and self.lidar.has_clients()

    def send(self, type_str, topic, payload, latched=False):
        target = self.lidar if is_lidar_type(type_str) else self.small
        target.send(type_str, topic, payload, latched=latched)

    def subscribe(self, topic, msg_type, callback):
        """Uplink handlers live on the small channel only (e.g. vehicle_control_cmd)."""
        self.small.subscribe(topic, msg_type, callback)


class DualMuxClient:
    """Consumer for DualMuxServer small+lidar; uplink send() uses the small channel."""

    def __init__(self, host, small_port, lidar_port, logger, on_frame, retry_seconds=2.0,
                 max_pending=64, mode='connect', bind='0.0.0.0'):
        self.small = MuxClient(host, small_port, logger, on_frame, retry_seconds=retry_seconds,
                               max_pending=max_pending, mode=mode, bind=bind)
        self.lidar = MuxClient(host, lidar_port, logger, on_frame, retry_seconds=retry_seconds,
                               max_pending=max_pending, mode=mode, bind=bind)

    def start(self):
        self.small.start()
        self.lidar.start()

    def stop(self):
        self.small.stop()
        self.lidar.stop()

    def send(self, type_str, topic, payload):
        return self.small.send(type_str, topic, payload)
