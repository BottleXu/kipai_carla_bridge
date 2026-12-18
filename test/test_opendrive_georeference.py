"""OpenDRIVE geoReference: CARLA y negation must match map/odom (KIAPI GNSS Y-flip)."""

import pytest

pytest.importorskip('pyproj')

from kiapi_carla_bridge.geo import OpenDriveGeoReference, UtmProjector  # noqa: E402

# KIAPI OpenDRIVE header offset (UTM zone 52N).
_KIAPI_PROJ = '+proj=utm +zone=52 +datum=WGS84 +units=m +no_defs'
_KIAPI_OFFSET = (444800.0, 3944600.0, 40.0)


def test_geolocation_applies_opendrive_y_negation():
    """odom ROS (319, +1245) <=> CARLA (319, -1245); lat must be ~35.655 not ~35.632."""
    geo = OpenDriveGeoReference(_KIAPI_PROJ, _KIAPI_OFFSET)
    # CARLA location for ROS odom y = +1245 (ros_y = -carla_y).
    latitude, longitude, altitude = geo.geolocation(319.0, -1245.0, 0.0)

    assert latitude == pytest.approx(35.654925, abs=1e-4)
    assert longitude == pytest.approx(128.393709, abs=1e-4)
    assert altitude == pytest.approx(40.0)

    # LocalCartesian relative to the CARLA/map origin matches odom XY, not the flipped Y.
    projector = UtmProjector()
    projector.origin = [*_KIAPI_OFFSET]
    easting, northing = projector.to_utm(latitude, longitude)
    assert easting - _KIAPI_OFFSET[0] == pytest.approx(319.0, abs=1e-3)
    assert northing - _KIAPI_OFFSET[1] == pytest.approx(1245.0, abs=1e-3)

    # Bug without y negation: northing = carla_y + oy -> lat ~35.632, local y -1245.
    from pyproj import Transformer
    wrong_lon, wrong_lat = Transformer.from_crs(_KIAPI_PROJ, 'EPSG:4326', always_xy=True).transform(
        319.0 + _KIAPI_OFFSET[0], -1245.0 + _KIAPI_OFFSET[1])
    assert wrong_lat == pytest.approx(35.632476, abs=1e-4)
    assert wrong_lat < 35.64
    assert latitude > 35.65
