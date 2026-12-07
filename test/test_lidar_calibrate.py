"""Tests of the pure computations in carla_010.tool.lidar_calibrate (no ROS, no CARLA)."""

import math

import numpy as np
import pytest
import yaml
from transforms3d.euler import euler2mat

from kiapi_carla_bridge.carla_010.tool import lidar_calibrate as lc

NOMINAL = np.eye(4)
NOMINAL[:3, 3] = (1.2, 0.0, 2.066)


def scan(height, pitch_deg, roll_deg, angles, steps=720, x=1.2):
    """
    Ground hits of a sensor `height` above a level road, physically tilted by pitch (ROS, + = nose
    down) and roll, expressed in its own frame. Returns (points in the sensor frame, channel).
    """
    tilt = euler2mat(math.radians(roll_deg), math.radians(pitch_deg), 0.0, 'sxyz')
    az = np.radians(np.linspace(-180, 180, steps, endpoint=False))
    points, channel = [], []
    for c, el in enumerate(np.radians(angles)):
        d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.full_like(az, np.sin(el))], axis=1)
        world = d @ tilt.T
        t = -height / world[:, 2]
        hit = (world[:, 2] < 0) & (t * np.hypot(world[:, 0], world[:, 1]) < 60.0)
        points.append(d[hit] * t[hit, None])
        channel.append(np.full(hit.sum(), c))
    return np.vstack(points), np.concatenate(channel)


def test_plane_round_trip():
    angles = np.linspace(-25.0, -2.0, 40)
    sensor, _ = scan(2.115, 1.05, 0.27, angles)
    base = sensor + NOMINAL[:3, 3]
    z0, a, b, _ = lc.fit_ground_plane(base, half_length=30.0)
    fwd, left = lc.plane_angles(a, b)
    assert fwd == pytest.approx(1.05, abs=0.02)
    assert left == pytest.approx(-0.27, abs=0.02)
    x, y, z, roll, pitch, yaw = lc.calibrated_pose(NOMINAL, z0, a, b)
    assert (x, y) == (1.2, 0.0)
    assert z == pytest.approx(2.115, abs=0.005)
    assert pitch == pytest.approx(1.05, abs=0.02)
    assert roll == pytest.approx(0.27, abs=0.02)
    assert yaw == pytest.approx(0.0, abs=0.01)
    spawn = lc.carla_spawn_point((x, y, z, roll, pitch, yaw), -1.484, 0.022)
    assert spawn[0] == pytest.approx(-0.284)
    assert spawn[2] == pytest.approx(z - 0.022, abs=0.001)
    assert spawn[3] == pytest.approx(0.27, abs=0.02)
    assert spawn[4] == pytest.approx(-1.05, abs=0.02)


def test_level_sensor_gives_nominal_pose():
    pose = lc.calibrated_pose(NOMINAL, 0.0, 0.0, 0.0)
    assert pose == pytest.approx((1.2, 0.0, 2.066, 0.0, 0.0, 0.0))


def test_channel_table_and_rings():
    angles = [-25.0, -19.58, -6.5, -6.39, -6.28, 4.83, 15.0]
    sensor, channel = scan(2.1, 0.0, 0.0, [a for a in angles if a < 0])
    table = lc.channel_table(lc.elevations_deg(sensor), channel, 5)
    assert table == pytest.approx(angles[:5], abs=1e-6)
    rings = lc.ring_clusters(lc.elevations_deg(sensor))
    err, missing, extra = lc.match_rings(rings, angles)
    assert err < 1e-6
    assert missing == [4.83, 15.0]
    assert extra == []


def test_format_angles_keeps_floats():
    text = lc.format_angles([-25.0, -6.5, 15.0, 0.1], per_line=2, indent=4)
    assert yaml.safe_load('k: ' + text)['k'] == [-25.0, -6.5, 15.0, 0.1]
    assert all(isinstance(v, float) for v in yaml.safe_load('k: ' + text)['k'])
    assert '\n' in text


CONFIG = """/**:
  ros__parameters:
    host: "1.2.3.4"
    mode:
      attach:
        sensors: "spawn"        # spawn: attach the sensors below
    # Sensors comment
    sensor_names: ["lidar", "imu"]
    sensors:
      lidar:
        type: "sensor.lidar.ray_cast"
        spawn_point: [-0.284, 0.0, 2.066, 0.0, 0.0, 0.0]
        attributes:
          range: 200.0
          channels: 128
          points_per_second: 1120000  # keep me
          upper_fov: 15.0
          lower_fov: -25.0
          rotation_frequency: 20.0
      imu:
        type: "sensor.other.imu"
        spawn_point: [-1.484, 0.0, 0.8, 0.0, 0.0, 89.0]
"""


def test_patch_sensor_block(tmp_path):
    angles = [-25.0] + [round(-6.5 + 0.11 * i, 2) for i in range(30)] + [15.0]
    spawn = [-0.284, 0.0, 2.115, 0.27, -1.05, 0.0]
    path = tmp_path / 'c.yaml'
    path.write_text(CONFIG)
    lc.write_config(str(path), 'lidar', spawn, angles, 'calibrated by {} test'.format(lc.TOOL))
    text = path.read_text()
    params = yaml.safe_load(text)['/**']['ros__parameters']
    lidar = params['sensors']['lidar']
    assert lidar['spawn_point'] == spawn
    assert lidar['channel_angles'] == pytest.approx(angles)
    assert set(lidar['attributes']) == {'range', 'points_per_second', 'rotation_frequency'}
    assert params['sensors']['imu']['spawn_point'] == [-1.484, 0.0, 0.8, 0.0, 0.0, 89.0]
    assert '# keep me' in text and '# Sensors comment' in text

    # A second run replaces the previous calibration instead of adding to it.
    spawn2 = [-0.284, 0.0, 2.2, 0.0, -1.0, 0.0]
    lc.write_config(str(path), 'lidar', spawn2, angles[:5], 'calibrated by {} again'.format(lc.TOOL))
    text2 = path.read_text()
    lidar = yaml.safe_load(text2)['/**']['ros__parameters']['sensors']['lidar']
    assert lidar['spawn_point'] == spawn2
    assert lidar['channel_angles'] == angles[:5]
    assert text2.count('calibrated by') == 1
    assert text2.count('channel_angles') == 1


def test_patch_unknown_sensor_leaves_file(tmp_path):
    path = tmp_path / 'c.yaml'
    path.write_text(CONFIG)
    with pytest.raises(ValueError):
        lc.write_config(str(path), 'radar', [0.0] * 6, [0.0], 'x')
    assert path.read_text() == CONFIG
