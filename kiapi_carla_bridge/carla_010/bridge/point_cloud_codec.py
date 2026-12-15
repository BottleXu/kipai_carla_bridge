"""
LiDAR PointCloud2 encode/decode via ROS 2 point_cloud_transport (PointCloudCodec).

Transports: raw (no compression), zstd, draco. Compressed frames use
point_cloud_interfaces/msg/CompressedPointCloud2 CDR on the mux lidar channel.
Requires point_cloud_transport_py and the matching plugins (zstd / draco).
"""

from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import PointCloud2

from kiapi_carla_bridge.carla_010.bridge.sensor_mux import (
    COMPRESSED_POINTCLOUD2_TYPE,
    POINTCLOUD2_TYPE,
)

_VALID = frozenset(('raw', 'zstd', 'draco'))
_codec = None
_codec_error = None


def valid_transports():
    return sorted(_VALID)


def normalize_transport(name):
    transport = str(name or 'raw').strip().lower()
    if transport not in _VALID:
        raise ValueError('mux.lidar_transport {!r} (expected {})'.format(
            name, '|'.join(sorted(_VALID))))
    return transport


def available():
    """True if point_cloud_transport_py PointCloudCodec can be imported."""
    try:
        _get_codec()
        return True
    except Exception:  # pylint: disable=broad-except
        return False


def require_transport(transport):
    """Raise if transport needs PCT plugins that are missing."""
    transport = normalize_transport(transport)
    if transport == 'raw':
        return transport
    if not available():
        raise RuntimeError(
            "mux.lidar_transport={!r} needs point_cloud_transport_py and plugins "
            "(sudo apt install ros-$ROS_DISTRO-point-cloud-transport-py "
            "ros-$ROS_DISTRO-point-cloud-transport-plugins); error: {}".format(
                transport, _codec_error))
    return transport


def _get_codec():
    global _codec, _codec_error
    if _codec is not None:
        return _codec
    if _codec_error is not None:
        raise RuntimeError(_codec_error)
    try:
        from point_cloud_transport_py import PointCloudCodec  # noqa: WPS433
        _codec = PointCloudCodec()
        return _codec
    except Exception as e:  # pylint: disable=broad-except
        _codec_error = str(e)
        raise RuntimeError(_codec_error) from e


def encode(transport, msg):
    """Return (mux_type_str, cdr_payload) for a PointCloud2."""
    transport = normalize_transport(transport)
    if not isinstance(msg, PointCloud2):
        raise TypeError('encode expects sensor_msgs/msg/PointCloud2')
    if transport == 'raw':
        return POINTCLOUD2_TYPE, bytes(serialize_message(msg))
    require_transport(transport)
    raw = bytes(serialize_message(msg))
    out = bytes(_get_codec().encode(transport, raw))
    if not out:
        raise RuntimeError('point_cloud_transport encode({!r}) failed'.format(transport))
    return COMPRESSED_POINTCLOUD2_TYPE, out


def decode_mux_payload(type_str, payload):
    """
    If type_str is CompressedPointCloud2, decode to PointCloud2 CDR.

    Returns (POINTCLOUD2_TYPE, pointcloud2_cdr) or (type_str, payload) unchanged.
    """
    if type_str != COMPRESSED_POINTCLOUD2_TYPE and not str(type_str).endswith(
            '/CompressedPointCloud2'):
        return type_str, payload
    require_transport('zstd')  # any non-raw: ensure codec loads
    from point_cloud_interfaces.msg import CompressedPointCloud2  # noqa: WPS433
    compressed = deserialize_message(payload, CompressedPointCloud2)
    transport = normalize_transport(compressed.format or 'zstd')
    if transport == 'raw':
        raise RuntimeError('CompressedPointCloud2.format is raw')
    out = bytes(_get_codec().decode(transport, bytes(payload)))
    if not out:
        raise RuntimeError('point_cloud_transport decode({!r}) failed'.format(transport))
    return POINTCLOUD2_TYPE, out
