"""
H.264 RTSP stream of one camera: CARLA BGRA frames -> x264enc -> stamp SEI -> MediaMTX (rtspclientsink).

Two pipelines, because a Python pad probe cannot replace buffer data:
  encode: appsrc (BGRx) ! videoconvert ! x264enc ! appsink   (Annex B, one access unit per buffer)
  send:   appsrc (H.264) ! h264parse ! rtspclientsink          (stamp SEI inserted in between)
push() never blocks the tick: both appsrc queues are leaky and drop the oldest data when full.
"""

import os
import threading
import time
from fractions import Fraction

from kiapi_carla_bridge.carla_010.bridge import h264_sei

SEND_ELEMENTS = ('appsrc', 'appsink', 'videoconvert', 'x264enc', 'h264parse', 'rtspclientsink')
RECEIVE_ELEMENTS = ('rtspsrc', 'rtph264depay', 'h264parse', 'appsink', 'appsrc', 'avdec_h264',
                    'videoconvert', 'jpegenc')

# x264enc and avdec_h264 shift smaller timestamps by their min_pts (1000 h); starting there keeps the
# output PTS equal to the input PTS, which maps encoded/decoded frames back to their stamps.
PTS_BASE = 1000 * 3600 * 1000000000

_gst = None
_gst_lock = threading.Lock()


def gst():
    """The initialized Gst module (import is deferred so RTSP-off bridges need no GStreamer)."""
    global _gst
    with _gst_lock:
        if _gst is None:
            # rtspsrc/rtspclientsink resolve proxies through libproxy, which crashes in exception
            # unwinding once the ROS libraries have loaded libunwind. RTSP here never uses a proxy.
            os.environ.setdefault('GIO_USE_PROXY_RESOLVER', 'dummy')
            import gi
            gi.require_version('Gst', '1.0')
            from gi.repository import Gst
            Gst.init(None)
            _warm_up(Gst)
            _gst = Gst
    return _gst


def new_buffer(data):
    """Gst.Buffer with a copy of data (Gst.Buffer.new_wrapped lets GStreamer free Python-owned memory)."""
    from gi.repository import Gst
    if not isinstance(data, bytes):
        data = bytes(data)
    buf = Gst.Buffer.new_allocate(None, len(data), None)
    buf.fill(0, data)
    return buf


def _warm_up(Gst):
    # PyGObject resolves attributes and methods lazily, and two threads resolving one at the same time
    # (tick thread and a GStreamer streaming thread) can crash the process; resolve them all here.
    _ = (Gst.FlowReturn.OK, Gst.MapFlags.READ, Gst.State.PLAYING, Gst.State.NULL, Gst.MessageType.ERROR,
         Gst.MessageType.EOS, Gst.SECOND, Gst.ElementFactory.find, Gst.parse_launch)
    buf = new_buffer(b'\x00')
    buf.pts = buf.dts = buf.duration = 0
    ok, info = buf.map(Gst.MapFlags.READ)
    if ok:
        _ = bytes(info.data)
        buf.unmap(info)
    pipeline = Gst.parse_launch('appsrc name=src format=time ! appsink name=sink sync=false')
    pipeline.set_state(Gst.State.PLAYING)
    pipeline.get_by_name('src').emit('push-buffer', buf)
    sample = pipeline.get_by_name('sink').emit('try-pull-sample', Gst.SECOND)
    if sample is not None:
        _ = sample.get_buffer().pts
    pipeline.get_bus().timed_pop_filtered(0, Gst.MessageType.ERROR | Gst.MessageType.EOS)
    pipeline.set_state(Gst.State.NULL)
    from gi.repository import GLib
    Gst.Message.new_error(None, GLib.Error('warm-up'), 'warm-up').parse_error()


def missing_elements(names):
    Gst = gst()
    return [name for name in names if Gst.ElementFactory.find(name) is None]


def stream_url(host, port, path_prefix, name):
    prefix = path_prefix.strip('/')
    return 'rtsp://{}:{}/{}'.format(host, int(port), '{}/{}'.format(prefix, name) if prefix else name)


class PipelineWatch:
    """Restarts a pipeline after an error or EOS (MediaMTX or the remote side restarted)."""

    def __init__(self, pipeline, name, logger, retry_seconds=2.0, on_restart=None):
        self.pipeline = pipeline
        self.name = name
        self.logger = logger
        self.retry_seconds = retry_seconds
        self.on_restart = on_restart
        self._stop = threading.Event()
        self._last_log = 0.0
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.pipeline.set_state(gst().State.PLAYING)
        self._thread.start()

    def _run(self):
        Gst = gst()
        bus = self.pipeline.get_bus()
        while not self._stop.is_set():
            msg = bus.timed_pop_filtered(int(0.5 * Gst.SECOND), Gst.MessageType.ERROR | Gst.MessageType.EOS)
            if msg is None:
                continue
            if msg.type == Gst.MessageType.ERROR:
                err, _ = msg.parse_error()
                text = err.message
            else:
                text = 'end of stream'
            now = time.monotonic()
            if now - self._last_log > 10.0:
                self._last_log = now
                self.logger.warn('{}: {}; retrying every {:.0f}s'.format(self.name, text, self.retry_seconds))
            self.pipeline.set_state(Gst.State.NULL)
            if self._stop.wait(self.retry_seconds):
                break
            if self.on_restart is not None:
                self.on_restart()
            self.pipeline.set_state(Gst.State.PLAYING)

    def stop(self):
        self._stop.set()
        self.pipeline.set_state(gst().State.NULL)
        if self._thread.is_alive():
            self._thread.join(2.0)


class RtspPublisher:

    def __init__(self, name, url, width, height, fps, bitrate_kbps, key_int, logger):
        Gst = gst()
        self.name = name
        self.url = url
        self.logger = logger
        rate = Fraction(fps).limit_denominator(1000)
        self._frame_ns = int(1e9 / fps)
        self._lock = threading.Lock()
        self._stamps = {}
        self._t0_ns = None
        self._last_pts = -1
        self._closed = False
        self._last_drop_log = 0.0

        self._encode = Gst.parse_launch(
            'appsrc name=src is-live=true format=time do-timestamp=false leaky-type=downstream '
            'max-buffers=2 caps=video/x-raw,format=BGRx,width={w},height={h},framerate={n}/{d} '
            '! videoconvert ! video/x-raw,format=I420 '
            '! x264enc tune=zerolatency speed-preset=ultrafast bframes=0 key-int-max={k} bitrate={b} '
            'byte-stream=true '
            '! video/x-h264,stream-format=byte-stream,alignment=au '
            '! appsink name=sink emit-signals=true sync=false max-buffers=8'.format(
                w=int(width), h=int(height), n=rate.numerator, d=rate.denominator, k=int(key_int),
                b=int(bitrate_kbps)))
        self._send = Gst.parse_launch(
            'appsrc name=src is-live=true format=time do-timestamp=true leaky-type=downstream '
            'max-buffers=30 caps=video/x-h264,stream-format=byte-stream,alignment=au '
            '! h264parse config-interval=-1 '
            '! rtspclientsink location={} protocols=tcp latency=0'.format(url))
        self._encode_src = self._encode.get_by_name('src')
        self._send_src = self._send.get_by_name('src')
        self._encode.get_by_name('sink').connect('new-sample', self._on_encoded)
        self._encode_watch = PipelineWatch(self._encode, name + ' encoder', logger)
        self._send_watch = PipelineWatch(self._send, name + ' -> ' + url, logger)
        self._encode_watch.start()
        self._send_watch.start()

    def push(self, bgra, sec, nanosec, frame):
        """Queue one frame (bytes-like BGRA); returns False if it was dropped."""
        Gst = gst()
        stamp_ns = int(sec) * 1000000000 + int(nanosec)
        with self._lock:
            if self._closed:
                return False
            if self._t0_ns is None or stamp_ns < self._t0_ns:
                self._t0_ns, self._last_pts = stamp_ns, -1
                self._stamps.clear()
            pts = PTS_BASE + stamp_ns - self._t0_ns
            if pts <= self._last_pts:
                return False
            self._last_pts = pts
            self._stamps[pts] = (int(sec), int(nanosec), int(frame))
        buf = new_buffer(bgra)
        buf.pts = pts
        buf.dts = pts
        buf.duration = self._frame_ns
        return self._encode_src.emit('push-buffer', buf) == Gst.FlowReturn.OK

    def _on_encoded(self, sink):
        Gst = gst()
        sample = sink.emit('pull-sample')
        if sample is None:
            return Gst.FlowReturn.OK
        buf = sample.get_buffer()
        ok, info = buf.map(Gst.MapFlags.READ)
        if not ok:
            return Gst.FlowReturn.OK
        try:
            au = bytes(info.data)
        finally:
            buf.unmap(info)
        with self._lock:
            stamp = self._stamps.pop(buf.pts, None)
            for pts in [p for p in self._stamps if p < buf.pts]:
                del self._stamps[pts]
        if stamp is None:
            self._log_drop('encoded frame without a stamp; the receiver drops it')
        else:
            au = h264_sei.insert(au, *stamp)
        # No timestamps: the send appsrc stamps buffers with its running time (do-timestamp), so a
        # restarted send pipeline does not wait for the old simulation time.
        self._send_src.emit('push-buffer', new_buffer(au))
        return Gst.FlowReturn.OK

    def _log_drop(self, text):
        now = time.monotonic()
        if now - self._last_drop_log > 10.0:
            self._last_drop_log = now
            self.logger.warn('{}: {}'.format(self.name, text))

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
        self._encode_watch.stop()
        self._send_watch.stop()
