"""
Calibrate the CARLA LiDAR of a bridge config from rosbags of the real vehicle.

The real point cloud is converted to base_link with the nominal TF of the sensor kit. A mount error
of the real sensor therefore shows up as a tilted and shifted ground plane. This tool measures that
plane on a flat route and puts the CARLA sensor where the real one physically is, so that the CARLA
cloud seen through the same nominal TF looks like the real one. It also extracts the per-channel
elevation table (channel_angles) of the real sensor.

  bag:  read rosbag2 directories (point cloud in base_link with a channel field, /tf_static, and
        optionally odometry and IMU), report per bag and pooled, print a config snippet, save the
        result with --output and patch the configs with --write.
  live: measure a CARLA bridge LiDAR topic (sensor frame) the same way and compare it with a
        calibration file written by bag --output.

Only frames with |acceleration| < --max-accel (from odometry) are used for the ground plane. The
yaw of the sensor cannot be seen in the ground plane and keeps its nominal value.

Usage:
  ros2 run kiapi_carla_bridge carla_lidar_calibrate_010 bag reference/ioniq5/rosbag/case_* \\
      --config config/010/ioniq5/wifi.yaml --sensor lidar --output calib.yaml [--write]
  ros2 run kiapi_carla_bridge carla_lidar_calibrate_010 live /carla/ego_vehicle/lidar --reference calib.yaml
"""

import argparse
import glob
import math
import os
import re
import sys
import time

import numpy as np
import yaml
from transforms3d.euler import mat2euler
from transforms3d.quaternions import quat2mat

TOOL = 'carla_lidar_calibrate_010'

# PointField datatype -> numpy type
_FIELD_TYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


# ---------------------------------------------------------------------------------------------
# Pure computations (no ROS)
# ---------------------------------------------------------------------------------------------

def transform_matrix(translation, quaternion_wxyz):
    m = np.eye(4)
    m[:3, :3] = quat2mat(quaternion_wxyz)
    m[:3, 3] = translation
    return m


def fit_ground_plane(xyz, half_length=20.0, half_width=6.0, max_z=0.5, threshold=0.05, iterations=150,
                     seed=0):
    """
    RANSAC + least squares plane z = z0 + a x + b y on the ground around the vehicle (base_link).

    Returns (z0, a, b, inliers) or None if there are too few candidate points.
    """
    sel = (np.abs(xyz[:, 0]) < half_length) & (np.abs(xyz[:, 1]) < half_width) & (xyz[:, 2] < max_z)
    if sel.sum() < 500:
        return None
    pts = xyz[sel].astype(float)
    design = np.c_[np.ones(len(pts)), pts[:, 0], pts[:, 1]]
    z = pts[:, 2]
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iterations):
        idx = rng.choice(len(pts), 3, replace=False)
        try:
            coef = np.linalg.solve(design[idx], z[idx])
        except np.linalg.LinAlgError:
            continue
        inliers = np.abs(design @ coef - z) < threshold
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.sum() < 100:
        return None
    coef = np.linalg.lstsq(design[best], z[best], rcond=None)[0]
    return float(coef[0]), float(coef[1]), float(coef[2]), int(best.sum())


def plane_angles(a, b):
    """Ground slopes [deg]: forward (+ = ground rises ahead = sensor tilted nose down), left."""
    return math.degrees(math.atan(a)), math.degrees(math.atan(b))


def elevations_deg(xyz_sensor):
    r = np.linalg.norm(xyz_sensor, axis=1)
    return np.degrees(np.arcsin(np.clip(xyz_sensor[:, 2] / np.maximum(r, 1e-6), -1.0, 1.0)))


def side_sectors(xyz_sensor, low=60.0, high=120.0):
    """
    Points to the left and right of the sensor. A motion-compensated cloud shifts points along the
    driving direction; ahead and behind that changes the elevation of near ground hits, at the
    sides it hardly does.
    """
    az = np.abs(np.degrees(np.arctan2(xyz_sensor[:, 1], xyz_sensor[:, 0])))
    return (az > low) & (az < high)


def channel_table(elevation, channel, n_channels, mask=None):
    """Median elevation per channel index (nan if the channel has no point)."""
    table = np.full(n_channels, np.nan)
    for c in range(n_channels):
        values = elevation[(channel == c) if mask is None else ((channel == c) & mask)]
        if len(values):
            table[c] = np.median(values)
    return table


def ring_clusters(elevation, gap=0.03, min_points=50):
    """Elevation rings of a cloud without a channel field: medians of clusters split at gaps."""
    e = np.sort(elevation)
    if len(e) == 0:
        return np.array([])
    splits = np.where(np.diff(e) > gap)[0] + 1
    rings = [np.median(part) for part in np.split(e, splits) if len(part) >= min_points]
    return np.array(rings)


def match_rings(rings, reference, tolerance=0.05):
    """(max error of matched rings, reference angles without ring, rings without reference)."""
    reference = np.asarray(reference, dtype=float)
    used = set()
    errors = []
    extra = []
    for ring in rings:
        i = int(np.argmin(np.abs(reference - ring)))
        if abs(reference[i] - ring) <= tolerance:
            used.add(i)
            errors.append(abs(reference[i] - ring))
        else:
            extra.append(float(ring))
    missing = [float(reference[i]) for i in range(len(reference)) if i not in used]
    return (max(errors) if errors else float('nan')), missing, extra


def azimuth_coverage(xyz_sensor, bin_deg=5.0):
    az = np.degrees(np.arctan2(xyz_sensor[:, 1], xyz_sensor[:, 0]))
    hist = np.histogram(az, bins=int(round(360.0 / bin_deg)), range=(-180.0, 180.0))[0]
    return hist


def azimuth_step(xyz_sensor, channel=None):
    """Median azimuth spacing [deg] along the most populated ring."""
    if channel is None:
        el = np.round(elevations_deg(xyz_sensor), 2)
        values, counts = np.unique(el, return_counts=True)
        mask = el == values[np.argmax(counts)]
    else:
        values, counts = np.unique(channel, return_counts=True)
        mask = channel == values[np.argmax(counts)]
    az = np.sort(np.degrees(np.arctan2(xyz_sensor[mask, 1], xyz_sensor[mask, 0])))
    if len(az) < 10:
        return float('nan')
    return float(np.median(np.diff(az)))


def calibrated_pose(nominal, z0, a, b):
    """
    Physical sensor pose relative to a level road, from the nominal base_link -> sensor transform
    (4x4) and the ground plane z = z0 + a x + b y seen through it.

    The sensor is rotated (about its own origin) so the plane becomes level; its height is the
    distance from the sensor to the plane. Returns (x, y, z, roll, pitch, yaw) in ROS base_link
    convention, angles in degrees.
    """
    s = nominal[:3, 3]
    normal = np.array([-a, -b, 1.0])
    normal /= np.linalg.norm(normal)
    up = np.array([0.0, 0.0, 1.0])
    axis = np.cross(normal, up)
    sin_angle = np.linalg.norm(axis)
    if sin_angle < 1e-12:
        correction = np.eye(3)
    else:
        axis /= sin_angle
        angle = math.atan2(sin_angle, float(np.dot(normal, up)))
        k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        correction = np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)
    rotation = correction @ nominal[:3, :3]
    height = (s[2] - (z0 + a * s[0] + b * s[1])) / math.sqrt(1.0 + a * a + b * b)
    roll, pitch, yaw = (math.degrees(v) for v in mat2euler(rotation, 'sxyz'))
    return float(s[0]), float(s[1]), float(height), roll, pitch, yaw


def carla_spawn_point(pose, rear_axle, origin_height=0.0):
    """
    ROS base_link pose (base_link on the ground) -> CARLA spawn_point relative to the actor origin,
    which has the rear axle at x=rear_axle and rests origin_height above the road.
    """
    x, y, z, roll, pitch, yaw = pose
    return [round(x + rear_axle, 3), round(-y, 3) + 0.0, round(z - origin_height, 3),
            round(roll, 2) + 0.0, round(-pitch, 2) + 0.0, round(-yaw, 2) + 0.0]


def format_angles(angles, per_line=12, indent=0):
    """Flow list of angles, wrapped; continuation lines are indented by `indent` + 1."""
    # Every item keeps a decimal point: a ROS 2 double array parameter rejects integers.
    items = []
    for v in angles:
        text = '{:.2f}'.format(v).rstrip('0')
        items.append(text + '0' if text.endswith('.') else text)
    lines = []
    for k in range(0, len(items), per_line):
        lines.append(', '.join(items[k:k + per_line]))
    return '[' + (',\n' + ' ' * (indent + 1)).join(lines) + ']'


def _indent(line):
    return len(line) - len(line.lstrip(' '))


def _is_content(line):
    stripped = line.strip()
    return stripped != '' and not stripped.startswith('#')


def _block_end(lines, start, indent):
    """Index after the block whose header line is lines[start] with indentation `indent`."""
    end = start + 1
    while end < len(lines) and (not _is_content(lines[end]) or _indent(lines[end]) > indent):
        end += 1
    # Trailing comments and blank lines belong to the next block.
    while end > start + 1 and not _is_content(lines[end - 1]):
        end -= 1
    return end


def _find_key(lines, start, end, key, indent=None):
    """First line that opens a mapping `key:` (no inline value, so mode.attach.sensors does not match)."""
    pattern = re.compile(r'^(\s*)' + re.escape(key) + r':\s*(#.*)?$')
    for i in range(start, end):
        m = pattern.match(lines[i])
        if m and (indent is None or len(m.group(1)) == indent):
            return i
    return None


def _value_end(lines, i):
    """Index after a key line, including continuation lines of a multi-line flow list."""
    if '[' in lines[i] and ']' not in lines[i].split('#')[0]:
        j = i + 1
        while j < len(lines) and ']' not in lines[j]:
            j += 1
        return j + 1
    return i + 1


def patch_sensor_block(text, sensor, spawn_point, channel_angles, comment):
    """
    Replace spawn_point and channel_angles of sensors.<sensor> in a bridge config, keeping all other
    lines and comments. Removes attributes.channels / upper_fov / lower_fov (channel_angles replaces
    them). Returns the new text.
    """
    lines = text.split('\n')
    sensors = _find_key(lines, 0, len(lines), 'sensors')
    if sensors is None:
        raise ValueError("no 'sensors:' section")
    sensors_end = _block_end(lines, sensors, _indent(lines[sensors]))
    child = next((_indent(line) for line in lines[sensors + 1:sensors_end] if _is_content(line)), None)
    head = _find_key(lines, sensors + 1, sensors_end, sensor, child)
    if head is None:
        raise ValueError("no sensors.{} block".format(sensor))
    end = _block_end(lines, head, child)
    field_indent = next((_indent(line) for line in lines[head + 1:end] if _is_content(line)), child + 2)
    pad = ' ' * field_indent

    block = lines[head + 1:end]
    out = []
    i = 0
    attributes_indent = None
    while i < len(block):
        line = block[i]
        stripped = line.strip()
        if stripped.startswith('# calibrated by ' + TOOL):
            i += 1
            continue
        if _indent(line) == field_indent and re.match(r'(spawn_point|channel_angles):', stripped):
            i = _value_end(block, i)
            continue
        if _indent(line) == field_indent and re.match(r'attributes:', stripped):
            attributes_indent = field_indent
        elif attributes_indent is not None and _is_content(line) and _indent(line) <= attributes_indent:
            attributes_indent = None
        if attributes_indent is not None and _indent(line) > attributes_indent and \
                re.match(r'(channels|upper_fov|lower_fov):', stripped):
            i += 1
            continue
        out.append(line)
        i += 1

    key = 'channel_angles: '
    new = [pad + '# ' + comment,
           pad + 'spawn_point: [' + ', '.join(repr(float(v)) for v in spawn_point) + ']',
           pad + key + format_angles(channel_angles, indent=field_indent + len(key))]
    type_line = next((k for k, l in enumerate(out) if l.strip().startswith('type:')), None)
    insert_at = 0 if type_line is None else type_line + 1
    out[insert_at:insert_at] = new
    lines[head + 1:end] = out
    return '\n'.join(lines)


def _sensor_params(data, sensor):
    params = next(iter(data.values()))['ros__parameters']
    return params['sensors'][sensor]


def write_config(path, sensor, spawn_point, channel_angles, comment):
    with open(path) as f:
        text = f.read()
    new_text = patch_sensor_block(text, sensor, spawn_point, channel_angles, comment)
    cfg = _sensor_params(yaml.safe_load(new_text), sensor)
    attrs = cfg.get('attributes', {}) or {}
    if [float(v) for v in cfg['spawn_point']] != [float(v) for v in spawn_point] or \
            not np.allclose(cfg['channel_angles'], channel_angles) or \
            any(k in attrs for k in ('channels', 'upper_fov', 'lower_fov')):
        raise ValueError('{}: patched YAML does not read back as expected, file left unchanged'.format(path))
    old = _sensor_params(yaml.safe_load(text), sensor)
    for key in set(old) | set(cfg):
        if key not in ('spawn_point', 'channel_angles', 'attributes') and old.get(key) != cfg.get(key):
            raise ValueError('{}: patch changed sensors.{}.{}, file left unchanged'.format(path, sensor, key))
    with open(path, 'w') as f:
        f.write(new_text)


def pooled(values):
    values = np.asarray(values, dtype=float)
    return float(np.median(values)) if len(values) else float('nan')


# ---------------------------------------------------------------------------------------------
# Bag analysis
# ---------------------------------------------------------------------------------------------

def _cloud_array(msg):
    names, formats, offsets = [], [], []
    for f in msg.fields:
        if f.datatype in _FIELD_TYPES and f.count == 1:
            names.append(f.name)
            formats.append(('>' if msg.is_bigendian else '<') + _FIELD_TYPES[f.datatype])
            offsets.append(f.offset)
    dtype = np.dtype({'names': names, 'formats': formats, 'offsets': offsets, 'itemsize': msg.point_step})
    return np.frombuffer(bytes(msg.data), dtype=dtype, count=msg.width * msg.height)


def _up_angles(rotation):
    """Pitch (+ = nose down) and roll (+ = ROS roll) of a body from its rotation in a gravity-aligned frame."""
    g = rotation.T @ np.array([0.0, 0.0, 1.0])
    return math.degrees(math.atan2(-g[0], g[2])), math.degrees(math.atan2(g[1], g[2]))


def _tf_chain(static, parent, child):
    m = np.eye(4)
    frame = child
    while frame != parent:
        if frame not in static:
            return None
        frame_parent, t = static[frame]
        m = t @ m
        frame = frame_parent
    return m


def _r2(x, y):
    if len(x) < 10 or np.std(x) == 0:
        return float('nan')
    design = np.c_[np.ones(len(x)), x]
    coef = np.linalg.lstsq(design, y, rcond=None)[0]
    res = y - design @ coef
    return float(1.0 - res.var() / y.var()) if y.var() > 0 else float('nan')


def analyze_bag(path, args):
    import rosbag2_py  # pylint: disable=import-outside-toplevel
    from rclpy.serialization import deserialize_message  # pylint: disable=import-outside-toplevel
    from rosidl_runtime_py.utilities import get_message  # pylint: disable=import-outside-toplevel

    storage = 'mcap' if glob.glob(os.path.join(path, '*.mcap')) else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if args.topic not in types:
        raise ValueError('{}: no topic {}'.format(path, args.topic))
    topics = [t for t in (args.topic, '/tf_static', args.odom_topic, args.imu_topic) if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    msg_types = {t: get_message(types[t]) for t in topics}

    static = {}
    odom, imu, frames, scan_times = [], [], [], []
    n = 0
    cloud_frame = None
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        t = stamp * 1e-9
        if topic == args.topic:
            # Header stamp straight from the CDR bytes (after the 4-byte encapsulation header), so
            # skipped clouds need no deserialization; the recording time jitters.
            sec, nanosec = np.frombuffer(data, dtype='<u4', count=2, offset=4)
            scan_times.append(float(sec) + float(nanosec) * 1e-9)
            n += 1
            if n % args.stride:
                continue
            msg = deserialize_message(data, msg_types[topic])
            cloud_frame = msg.header.frame_id
            frames.append((t, _cloud_array(msg)))
        elif topic == '/tf_static':
            for tr in deserialize_message(data, msg_types[topic]).transforms:
                v, q = tr.transform.translation, tr.transform.rotation
                static[tr.child_frame_id] = (tr.header.frame_id,
                                             transform_matrix((v.x, v.y, v.z), (q.w, q.x, q.y, q.z)))
        elif topic == args.odom_topic:
            m = deserialize_message(data, msg_types[topic])
            p, q = m.pose.pose.position, m.pose.pose.orientation
            pitch, _ = _up_angles(quat2mat((q.w, q.x, q.y, q.z)))
            odom.append((t, p.x, p.y, p.z, m.twist.twist.linear.x, m.twist.twist.angular.z, pitch))
        else:
            q = deserialize_message(data, msg_types[topic]).orientation
            imu.append((t, quat2mat((q.w, q.x, q.y, q.z))))
    if not frames:
        raise ValueError('{}: no point cloud'.format(path))
    nominal = _tf_chain(static, cloud_frame, args.lidar_frame)
    if nominal is None:
        raise ValueError('{}: no /tf_static chain {} -> {}'.format(path, cloud_frame, args.lidar_frame))
    if 'channel' not in frames[0][1].dtype.names:
        raise ValueError('{}: point cloud has no channel field'.format(path))
    to_sensor = np.linalg.inv(nominal)

    # case_3_rosbag2_2025_11_07-16_55_00 -> case_3
    name = os.path.basename(os.path.normpath(path)).split('_rosbag2')[0] or os.path.basename(path)
    result = {'name': name, 'cloud_frame': cloud_frame,
              'nominal': nominal, 'scans': len(scan_times),
              'rate': float(1.0 / np.median(np.diff(scan_times))) if len(scan_times) > 1 else float('nan')}

    # Per sampled frame: ground plane, channel table, coverage.
    rows, tables, min_bin, empty_bins, steps, counts, min_range = [], [], [], [], [], [], []
    n_channels = None
    for t, cloud in frames:
        xyz = np.stack([cloud['x'], cloud['y'], cloud['z']], axis=1).astype(float)
        finite = np.isfinite(xyz).all(axis=1)
        xyz = xyz[finite]
        channel = cloud['channel'][finite].astype(int)
        n_channels = max(n_channels or 0, int(channel.max()) + 1)
        sensor = xyz @ to_sensor[:3, :3].T + to_sensor[:3, 3]
        tables.append(channel_table(elevations_deg(sensor), channel, n_channels, side_sectors(sensor)))
        hist = azimuth_coverage(sensor)
        min_bin.append(int(hist.min()))
        empty_bins.append(int((hist == 0).sum()))
        steps.append(azimuth_step(sensor, channel))
        counts.append(len(xyz))
        min_range.append(float(np.linalg.norm(sensor, axis=1).min()))
        plane = fit_ground_plane(xyz)
        if plane is not None:
            rows.append((t,) + plane)
    tables = np.array([np.pad(tb, (0, n_channels - len(tb)), constant_values=np.nan) for tb in tables])
    with np.errstate(all='ignore'):
        result['channel_table'] = np.nanmedian(tables, axis=0)
    result.update(min_bin=min(min_bin), empty_bins=max(empty_bins), az_step=float(np.nanmedian(steps)),
                  points=int(np.median(counts)), min_range=min(min_range))

    if not rows:
        raise ValueError('{}: no ground plane found'.format(path))
    planes = np.array(rows)  # t, z0, a, b, inliers
    quasi = np.ones(len(planes), dtype=bool)
    ax = ay = None
    if len(odom) > 30:
        o = np.array(odom)
        acc = np.convolve(np.gradient(o[:, 4], o[:, 0]), np.ones(25) / 25.0, 'same')
        ax = np.interp(planes[:, 0], o[:, 0], acc)
        ay = np.interp(planes[:, 0], o[:, 0], o[:, 4] * o[:, 5])
        speed = np.interp(planes[:, 0], o[:, 0], o[:, 4])
        quasi = (np.abs(ax) < args.max_accel) & (np.abs(ay) < args.max_accel) & (speed > 1.0)
        # Road grade over 10 m of path from the localization height (+ = downhill ahead).
        s = np.r_[0.0, np.cumsum(np.hypot(np.diff(o[:, 1]), np.diff(o[:, 2])))]
        grades = []
        for i in range(len(o)):
            if o[i, 4] < 1.0:
                continue
            j, k = np.searchsorted(s, s[i] + 5.0), np.searchsorted(s, s[i] - 5.0)
            if j < len(s) and s[j] - s[k] >= 8.0:
                grades.append(-math.degrees(math.atan2(o[j, 3] - o[k, 3], s[j] - s[k])))
        grades = np.array(grades)
        result.update(path_length=float(s[-1]), z_range=(float(o[:, 3].min()), float(o[:, 3].max())),
                      max_speed=float(o[:, 4].max()), ndt_pitch=float(np.median(o[:, 6])),
                      grade_median=float(np.median(grades)) if len(grades) else float('nan'),
                      grade_p95=float(np.percentile(np.abs(grades), 95)) if len(grades) else float('nan'))
    else:
        result['odometry'] = 'missing ({}): all frames used'.format(args.odom_topic)
    r_base_imu = _tf_chain(static, cloud_frame, args.imu_frame) if imu else None
    if r_base_imu is not None:
        times = np.array([v[0] for v in imu])
        angles = np.array([_up_angles(r @ r_base_imu[:3, :3].T) for _, r in imu])
        result['imu_pitch'] = float(np.median(np.interp(planes[:, 0], times, angles[:, 0])))
        result['imu_roll'] = float(np.median(np.interp(planes[:, 0], times, angles[:, 1])))

    slopes = np.array([plane_angles(a, b) for a, b in planes[:, 2:4]])
    if ax is not None:
        result['r2_pitch_ax'] = _r2(ax, slopes[:, 0])
        result['r2_roll_ay'] = _r2(ay, slopes[:, 1])
    q = planes[quasi]
    result.update(frames=len(planes), quasi=int(quasi.sum()), planes=q,
                  z0=pooled(q[:, 1]), pitch=pooled(slopes[quasi, 0]), roll=pooled(slopes[quasi, 1]),
                  pitch_iqr=tuple(np.percentile(slopes[quasi, 0], [25, 75])) if quasi.any() else (np.nan, np.nan))
    return result


def _fmt(v, spec='{:.2f}'):
    return 'n/a' if v is None or (isinstance(v, float) and math.isnan(v)) else spec.format(v)


def print_bag_report(results, excluded):
    print('{:<10} {:>6} {:>8} {:>8} {:>8} {:>10} {:>10} {:>8} {:>9} {:>8}'.format(
        'bag', 'quasi', 'z0[m]', 'fwd[deg]', 'left', 'imu fwd', 'imu left', 'ndt fwd', 'grade p95', 'points'))
    for r in results:
        print('{:<10} {:>6} {:>8} {:>8} {:>8} {:>10} {:>10} {:>8} {:>9} {:>8}{}'.format(
            r['name'], '{}/{}'.format(r['quasi'], r['frames']), _fmt(r['z0'], '{:.3f}'), _fmt(r['pitch']),
            _fmt(r['roll']), _fmt(r.get('imu_pitch')), _fmt(r.get('imu_roll')), _fmt(r.get('ndt_pitch')),
            _fmt(r.get('grade_p95')), r['points'],
            '  EXCLUDED: ' + excluded[r['name']] if r['name'] in excluded else ''))
    print()
    for r in results:
        print('{}: {} scans at {:.2f} Hz, az step {:.3f} deg, empty 5-deg bins {}, min bin {}, min range {:.2f} m'
              .format(r['name'], r['scans'], r['rate'], r['az_step'], r['empty_bins'], r['min_bin'], r['min_range']))
        if 'path_length' in r:
            print('  path {:.0f} m, height {:.2f}..{:.2f} m, max {:.1f} m/s, grade median {:.2f} deg, '
                  'R2 fwd~ax {}, left~ay {}'.format(r['path_length'], r['z_range'][0], r['z_range'][1], r['max_speed'],
                                                    r['grade_median'], _fmt(r.get('r2_pitch_ax')),
                                                    _fmt(r.get('r2_roll_ay'))))
        else:
            print('  odometry {}'.format(r['odometry']))


def calibrate(results, args):
    excluded = {}
    for r in results:
        if r['quasi'] < args.min_frames:
            excluded[r['name']] = 'only {} quasi-static frames (< {})'.format(r['quasi'], args.min_frames)
        elif r.get('grade_p95', 0.0) > args.max_grade:
            excluded[r['name']] = 'road grade p95 {:.2f} deg (> {})'.format(r['grade_p95'], args.max_grade)
    used = [r for r in results if r['name'] not in excluded]
    if not used:
        raise ValueError('no usable bag')
    nominal = used[0]['nominal']
    for r in used[1:]:
        if not np.allclose(r['nominal'], nominal, atol=1e-6):
            raise ValueError('nominal TF of {} differs from {}'.format(r['name'], used[0]['name']))
    planes = np.vstack([r['planes'] for r in used])
    z0, a, b = (float(np.median(planes[:, k])) for k in (1, 2, 3))
    pose = calibrated_pose(nominal, z0, a, b)
    with np.errstate(all='ignore'):
        table = np.nanmedian(np.array([r['channel_table'] for r in used]), axis=0)
    if np.isnan(table).any():
        raise ValueError('channels without points in every bag: {}'.format(np.where(np.isnan(table))[0].tolist()))
    angles = sorted(round(float(v), 2) for v in table)
    pitch, roll = plane_angles(a, b)
    return {
        'excluded': excluded, 'used': [r['name'] for r in used], 'frames': int(len(planes)),
        'ground': {'z0': z0, 'forward_deg': pitch, 'left_deg': roll},
        'pose': pose, 'nominal': nominal, 'channel_angles': angles,
        'spawn_point': carla_spawn_point(pose, args.rear_axle, args.origin_height),
        'tables': {r['name']: r['channel_table'] for r in used},
    }


def calibration_file(cal, results, args):
    n = cal['nominal']
    roll, pitch, yaw = (math.degrees(v) for v in mat2euler(n[:3, :3], 'sxyz'))
    per_bag = {}
    for r in results:
        per_bag[r['name']] = {k: (round(float(r[k]), 4) if isinstance(r.get(k), (float, np.floating)) else r.get(k))
                              for k in ('quasi', 'frames', 'z0', 'pitch', 'roll', 'imu_pitch', 'imu_roll',
                                        'ndt_pitch', 'grade_p95', 'rate', 'az_step', 'points', 'empty_bins')}
        if r['name'] in cal['excluded']:
            per_bag[r['name']]['excluded'] = cal['excluded'][r['name']]
    return {
        'tool': TOOL,
        'created': time.strftime('%Y-%m-%d %H:%M:%S'),
        'sensor': args.sensor,
        'lidar_frame': args.lidar_frame,
        'rear_axle': args.rear_axle,
        'origin_height': args.origin_height,
        'nominal': {'xyz': [round(float(v), 4) for v in n[:3, 3]],
                    'rpy_deg': [round(roll, 4), round(pitch, 4), round(yaw, 4)]},
        'ground': {k: round(v, 4) for k, v in cal['ground'].items()},
        'pose_ros': [round(v, 4) for v in cal['pose']],
        'spawn_point': cal['spawn_point'],
        'channel_angles': cal['channel_angles'],
        'scan': {'rate': round(pooled([r['rate'] for r in results]), 3),
                 'az_step': round(pooled([r['az_step'] for r in results]), 4),
                 'points': int(pooled([r['points'] for r in results]))},
        'frames': cal['frames'],
        'bags': per_bag,
    }


def run_bag(args):
    paths = sorted({p for pattern in args.bags for p in glob.glob(pattern)} or set(args.bags))
    paths = [p for p in paths if os.path.isdir(p)]
    if not paths:
        print('no rosbag2 directory matches {}'.format(' '.join(args.bags)))
        return 1
    results = []
    for path in paths:
        start = time.time()
        print('reading {} ...'.format(path), flush=True)
        try:
            results.append(analyze_bag(path, args))
        except (ValueError, RuntimeError) as e:
            print('  skipped: {}'.format(e))
            continue
        print('  {} sampled frames in {:.0f}s'.format(results[-1]['frames'], time.time() - start), flush=True)
    if not results:
        return 1
    try:
        cal = calibrate(results, args)
    except ValueError as e:
        print_bag_report(results, {})
        print('calibration failed: {}'.format(e))
        return 1
    print()
    print_bag_report(results, cal['excluded'])
    g = cal['ground']
    x, y, z, roll, pitch, yaw = cal['pose']
    print()
    print('pooled ({} quasi-static frames of {}): ground z0 {:.3f} m, forward {:+.2f} deg, left {:+.2f} deg'.format(
        cal['frames'], ', '.join(cal['used']), g['z0'], g['forward_deg'], g['left_deg']))
    print('physical sensor pose (ROS base_link): xyz ({:.3f}, {:.3f}, {:.3f}) rpy ({:+.2f}, {:+.2f}, {:+.2f}) deg'
          .format(x, y, z, roll, pitch, yaw))
    print('yaw is not observable from the ground plane and keeps its nominal value')
    tables = np.array([np.sort(t) for t in cal['tables'].values()])
    print('channel table: {} channels, {:.2f}..{:.2f} deg, max spread between bags {:.3f} deg'.format(
        len(cal['channel_angles']), cal['channel_angles'][0], cal['channel_angles'][-1],
        float(np.max(tables.max(axis=0) - tables.min(axis=0)))))
    comment = 'calibrated by {} from {} ({} frames): ground z0 {:.3f} m, fwd {:+.2f}, left {:+.2f} deg'.format(
        TOOL, ', '.join(cal['used']), cal['frames'], g['z0'], g['forward_deg'], g['left_deg'])
    print()
    print('config snippet (sensors.{}):'.format(args.sensor))
    print('  # ' + comment)
    print('  spawn_point: {}'.format(cal['spawn_point']))
    print('  channel_angles: ' + format_angles(cal['channel_angles'], indent=len('  channel_angles: ')))
    if args.output:
        with open(args.output, 'w') as f:
            f.write('# LiDAR calibration from rosbags, written by {}. Reference for "{} live".\n'.format(TOOL, TOOL))
            yaml.safe_dump(calibration_file(cal, results, args), f, sort_keys=False, default_flow_style=None,
                           width=120)
        print('\nwritten {}'.format(args.output))
    if args.write:
        if not args.config:
            print('--write needs --config')
            return 1
        for path in args.config:
            try:
                write_config(path, args.sensor, cal['spawn_point'], cal['channel_angles'], comment)
            except (OSError, ValueError, KeyError) as e:
                print('{}: not written: {}'.format(path, e))
                return 1
            print('patched {}'.format(path))
    return 0


# ---------------------------------------------------------------------------------------------
# Live check
# ---------------------------------------------------------------------------------------------

def measure_live(topic, count, timeout):
    import rclpy  # pylint: disable=import-outside-toplevel
    from rclpy.qos import qos_profile_sensor_data  # pylint: disable=import-outside-toplevel
    from sensor_msgs.msg import PointCloud2  # pylint: disable=import-outside-toplevel

    rclpy.init()
    node = rclpy.create_node('lidar_calibrate_live')
    received = []

    def on_cloud(msg):
        if len(received) < count:
            received.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, _cloud_array(msg)))

    node.create_subscription(PointCloud2, topic, on_cloud, qos_profile_sensor_data)
    deadline = time.monotonic() + timeout
    while len(received) < count and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    return received


def run_live(args):
    with open(args.reference) as f:
        ref = yaml.safe_load(f)
    clouds = measure_live(args.topic, args.count, args.timeout)
    if len(clouds) < 3:
        print('only {} messages on {} within {}s'.format(len(clouds), args.topic, args.timeout))
        return 1
    nominal_rpy = [math.radians(v) for v in ref['nominal']['rpy_deg']]
    from transforms3d.euler import euler2mat  # pylint: disable=import-outside-toplevel
    nominal = np.eye(4)
    nominal[:3, :3] = euler2mat(*nominal_rpy, 'sxyz')
    nominal[:3, 3] = ref['nominal']['xyz']

    planes, rings, empty, steps, counts = [], [], [], [], []
    for _, cloud in clouds:
        sensor = np.stack([cloud['x'], cloud['y'], cloud['z']], axis=1).astype(float)
        sensor = sensor[np.isfinite(sensor).all(axis=1)]
        base = sensor @ nominal[:3, :3].T + nominal[:3, 3]
        plane = fit_ground_plane(base)
        if plane is not None:
            planes.append(plane)
        rings.append(ring_clusters(elevations_deg(sensor)))
        empty.append(int((azimuth_coverage(sensor) == 0).sum()))
        steps.append(azimuth_step(sensor))
        counts.append(len(sensor))
    times = np.array([t for t, _ in clouds])
    rate = float(1.0 / np.median(np.diff(times)))
    if not planes:
        print('no ground plane found (spawn the vehicle on an open, flat road)')
        return 1
    z0 = pooled([p[0] for p in planes])
    fwd, left = plane_angles(pooled([p[1] for p in planes]), pooled([p[2] for p in planes]))
    all_rings = ring_clusters(np.concatenate(rings), min_points=max(1, len(rings) // 2))
    err, missing, extra = match_rings(all_rings, ref['channel_angles'])
    g = ref['ground']

    checks = [
        ('channel elevations (max error {} deg, {} rings, {} without points, {} unknown)'.format(
            _fmt(err, '{:.3f}'), len(all_rings), len(missing), len(extra)),
         not math.isnan(err) and err <= args.angle_tolerance and not extra),
        ('ground z0 {:.3f} m (ref {:.3f})'.format(z0, g['z0']), abs(z0 - g['z0']) <= args.z_tolerance),
        ('ground forward {:+.2f} deg (ref {:+.2f})'.format(fwd, g['forward_deg']),
         abs(fwd - g['forward_deg']) <= args.pitch_tolerance),
        ('azimuth coverage: max {} empty 5-deg bins'.format(max(empty)), max(empty) == 0),
        ('rate {:.2f} Hz (ref {:.2f})'.format(rate, ref['scan']['rate']), abs(rate - ref['scan']['rate']) < 0.5),
    ]
    if args.density:
        step = pooled(steps)
        checks.append(('azimuth step {:.3f} deg (ref {:.3f})'.format(step, ref['scan']['az_step']),
                       abs(step - ref['scan']['az_step']) <= 0.05))
    print('{} messages on {}'.format(len(clouds), args.topic))
    print('ground left {:+.2f} deg (ref {:+.2f}, informational)'.format(left, g['left_deg']))
    # Returns per scan depend on the scene (rays into open sky give no point), so they are not checked.
    print('azimuth step {:.3f} deg, {} points per scan (ref {}, informational)'.format(
        pooled(steps), int(pooled(counts)), ref['scan']['points']))
    if missing:
        print('reference channels without points: {}'.format(', '.join('{:.2f}'.format(v) for v in missing)))
    if extra:
        print('rings not in the reference: {}'.format(', '.join('{:.2f}'.format(v) for v in extra)))
    ok = True
    for text, passed in checks:
        print('  [{}] {}'.format('PASS' if passed else 'FAIL', text))
        ok = ok and passed
    return 0 if ok else 2


def main(argv=None):
    parser = argparse.ArgumentParser(description='Calibrate the CARLA LiDAR from rosbags of the real vehicle.')
    sub = parser.add_subparsers(dest='command', required=True)

    bag = sub.add_parser('bag', help='calibrate from rosbag2 directories')
    bag.add_argument('bags', nargs='+', help='rosbag2 directories (globs allowed)')
    bag.add_argument('--topic', default='/sensing/lidar/concatenated/pointcloud',
                     help='point cloud with x, y, z and channel fields')
    bag.add_argument('--lidar-frame', default='velodyne_top', help='sensor frame in /tf_static')
    bag.add_argument('--odom-topic', default='/localization/kinematic_state')
    bag.add_argument('--imu-topic', default='/novatel/oem7/imu/data')
    bag.add_argument('--imu-frame', default='imu_link', help='IMU frame in /tf_static')
    bag.add_argument('--stride', type=int, default=10, help='use every n-th point cloud')
    bag.add_argument('--max-accel', type=float, default=0.3, help='quasi-static limit [m/s^2]')
    bag.add_argument('--min-frames', type=int, default=50, help='bags with fewer quasi-static frames are excluded')
    bag.add_argument('--max-grade', type=float, default=1.0, help='bags with road grade p95 above [deg] are excluded')
    bag.add_argument('--rear-axle', type=float, default=-1.484,
                     help='x of the rear axle (base_link) from the CARLA actor origin [m]')
    bag.add_argument('--origin-height', type=float, default=0.022,
                     help='height of the CARLA actor origin above the road when the vehicle rests [m] '
                          '(vehicle.kiapi.ioniq5: 0.021..0.023 by world.ground_projection)')
    bag.add_argument('--sensor', default='lidar', help='sensor name in the bridge config')
    bag.add_argument('--config', nargs='+', help='bridge configs to patch with --write')
    bag.add_argument('--output', help='write the calibration (reference for live) to this YAML file')
    bag.add_argument('--write', action='store_true', help='patch spawn_point and channel_angles in --config')

    live = sub.add_parser('live', help='check a CARLA LiDAR topic against a calibration file')
    live.add_argument('topic', help='PointCloud2 in the sensor frame, e.g. /carla/ego_vehicle/lidar')
    live.add_argument('--reference', required=True, help='calibration file written by bag --output')
    live.add_argument('--count', type=int, default=20, help='messages to measure')
    live.add_argument('--timeout', type=float, default=30.0, help='wait for the messages [s, wall clock]')
    live.add_argument('--density', action='store_true', help='also compare the azimuth step (real density)')
    live.add_argument('--angle-tolerance', type=float, default=0.02, help='channel elevation [deg]')
    live.add_argument('--z-tolerance', type=float, default=0.02, help='ground z0 [m]')
    live.add_argument('--pitch-tolerance', type=float, default=0.1, help='ground forward slope [deg]')

    args, _ = parser.parse_known_args(argv)
    if args.command == 'bag':
        return run_bag(args)
    return run_live(args)


if __name__ == '__main__':
    sys.exit(main())
