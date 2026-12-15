import numpy as np
import pytest

pytest.importorskip('carla')

from kiapi_carla_bridge.carla_010.bridge.sensors import channel_groups  # noqa: E402


def _expand(groups):
    angles = []
    for upper, lower, channels in groups:
        angles.extend(np.linspace(upper, lower, channels) if channels > 1 else [upper])
    return np.sort(angles)


def test_dense_run_and_singles():
    dense = np.round(np.linspace(-6.5, 4.83, 104), 2)
    angles = [-25.0, -19.6, -16.0] + list(dense) + [5.0, 9.7, 15.0]
    groups = channel_groups(angles)
    assert sum(g[2] for g in groups) == len(angles)
    assert [g for g in groups if g[2] > 1] == [(4.83, -6.5, 104)]
    assert np.max(np.abs(_expand(groups) - np.sort(angles))) <= 0.015
    assert groups[0][0] == 15.0


def test_rounding_jitter_stays_in_one_run():
    angles = [round(-3.0 + 0.11 * i + (0.01 if i % 7 == 3 else 0.0), 2) for i in range(20)]
    groups = channel_groups(angles)
    assert len(groups) == 1 and groups[0][2] == 20


def test_irregular_angles_are_single():
    groups = channel_groups([-25.0, -19.6, -16.0, -13.6])
    assert all(g[2] == 1 for g in groups)
