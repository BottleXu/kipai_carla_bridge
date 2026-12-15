"""Time of day and weather values of the GUI's time-weather tab (CARLA 0.10.0 WeatherParameters, no Qt).

The sun position of a date and time comes from the NOAA general solar position equations (about 0.5 deg)
at the latitude/longitude of the map origin.
"""

import calendar
import datetime
import math

KST = datetime.timezone(datetime.timedelta(hours=9), 'KST')
UTM52N = 'EPSG:32652'
# CARLA sun_azimuth_angle = true bearing of the sun (clockwise from north) + this. Not documented by CARLA:
# 90 assumes the sun light points along its azimuth as an Unreal yaw (x east, y south). Adjustable in the GUI.
SUN_AZIMUTH_OFFSET = 90.0

# key, label, min, max, step, decimals, suffix
SUN_PARAMS = (
    ('sun_altitude_angle', '고도', -90.0, 90.0, 1.0, 1, '°'),
    ('sun_azimuth_angle', '방위각', 0.0, 360.0, 1.0, 1, '°'),
)
WEATHER_PARAMS = (
    ('cloudiness', '구름', 0.0, 100.0, 1.0, 0, ''),
    ('precipitation', '비', 0.0, 100.0, 1.0, 0, ''),
    ('precipitation_deposits', '물웅덩이', 0.0, 100.0, 1.0, 0, ''),
    ('wetness', '노면 젖음', 0.0, 100.0, 1.0, 0, ''),
    ('wind_intensity', '바람', 0.0, 100.0, 1.0, 0, ''),
    ('fog_density', '안개 농도', 0.0, 100.0, 1.0, 0, ''),
    ('fog_distance', '안개 시작 거리', 0.0, 500.0, 1.0, 2, ' m'),
    ('fog_falloff', '안개 높이 감쇠', 0.0, 5.0, 0.1, 2, ''),
    ('dust_storm', '황사', 0.0, 100.0, 1.0, 0, ''),
)
SCATTERING_PARAMS = (
    ('scattering_intensity', '산란 세기', 0.0, 10.0, 0.1, 2, ''),
    ('mie_scattering_scale', 'Mie 산란', 0.0, 5.0, 0.01, 3, ''),
    ('rayleigh_scattering_scale', 'Rayleigh 산란', 0.0, 2.0, 0.001, 4, ''),
)
WEATHER_KEYS = tuple(p[0] for p in SUN_PARAMS + WEATHER_PARAMS + SCATTERING_PARAMS)
# carla.WeatherParameters presets (Default is all -1 and left out). Their sun_azimuth_angle is -1 too.
PRESETS = (
    'ClearNoon', 'CloudyNoon', 'WetNoon', 'WetCloudyNoon', 'SoftRainNoon', 'MidRainyNoon', 'HardRainNoon',
    'ClearSunset', 'CloudySunset', 'WetSunset', 'WetCloudySunset', 'SoftRainSunset', 'MidRainSunset',
    'HardRainSunset',
    'ClearNight', 'CloudyNight', 'WetNight', 'WetCloudyNight', 'SoftRainNight', 'MidRainyNight', 'HardRainNight',
    'DustStorm',
)
# ClearNoon, shown until the server's weather is read.
INITIAL_WEATHER = {
    'sun_altitude_angle': 45.0, 'sun_azimuth_angle': 0.0, 'cloudiness': 5.0, 'precipitation': 0.0,
    'precipitation_deposits': 0.0, 'wetness': 0.0, 'wind_intensity': 10.0, 'fog_density': 2.0,
    'fog_distance': 0.75, 'fog_falloff': 0.1, 'dust_storm': 0.0, 'scattering_intensity': 1.0,
    'mie_scattering_scale': 0.03, 'rayleigh_scattering_scale': 0.0331,
}
# Simulated seconds per wall clock second of "시간 흐름".
TIME_SPEEDS = (1, 10, 60, 300, 600, 3600)


def weather_to_dict(weather):
    """WEATHER_KEYS values of a carla.WeatherParameters."""
    return {key: float(getattr(weather, key)) for key in WEATHER_KEYS}


def preset_values(current, preset):
    """current with the values of a preset; its negative values (e.g. sun_azimuth_angle -1) keep current."""
    values = dict(current)
    for key, value in preset.items():
        if value >= 0.0 or key == 'sun_altitude_angle':
            values[key] = value
    return values


def origin_latlon(offset, proj=None):
    """(latitude, longitude) of the CARLA origin: (offset x, offset y) in the OpenDRIVE geoReference proj
    (UTM52N if None)."""
    from pyproj import Transformer  # pylint: disable=import-outside-toplevel
    transformer = Transformer.from_crs(proj or UTM52N, 'EPSG:4326', always_xy=True)
    lon, lat = transformer.transform(offset[0], offset[1])
    return float(lat), float(lon)


def sun_position(lat, lon, when):
    """(altitude, bearing) of the sun in degrees at an aware datetime; bearing clockwise from north."""
    utc = when.astimezone(datetime.timezone.utc)
    hours = utc.hour + utc.minute / 60.0 + utc.second / 3600.0
    days = 366 if calendar.isleap(utc.year) else 365
    g = 2.0 * math.pi / days * (utc.timetuple().tm_yday - 1 + (hours - 12.0) / 24.0)
    eqtime = 229.18 * (0.000075 + 0.001868 * math.cos(g) - 0.032077 * math.sin(g)
                       - 0.014615 * math.cos(2 * g) - 0.040849 * math.sin(2 * g))
    decl = (0.006918 - 0.399912 * math.cos(g) + 0.070257 * math.sin(g) - 0.006758 * math.cos(2 * g)
            + 0.000907 * math.sin(2 * g) - 0.002697 * math.cos(3 * g) + 0.00148 * math.sin(3 * g))
    solar_minutes = hours * 60.0 + eqtime + 4.0 * lon
    ha = math.radians(solar_minutes / 4.0 - 180.0)
    phi = math.radians(lat)
    cos_zenith = math.sin(phi) * math.sin(decl) + math.cos(phi) * math.cos(decl) * math.cos(ha)
    altitude = 90.0 - math.degrees(math.acos(max(-1.0, min(1.0, cos_zenith))))
    bearing = math.degrees(math.atan2(math.sin(ha), math.cos(ha) * math.sin(phi) - math.tan(decl) * math.cos(phi)))
    return altitude, (bearing + 180.0) % 360.0


def carla_sun(lat, lon, when, azimuth_offset=SUN_AZIMUTH_OFFSET):
    """(sun_altitude_angle, sun_azimuth_angle) for CARLA at an aware datetime."""
    altitude, bearing = sun_position(lat, lon, when)
    return altitude, (bearing + azimuth_offset) % 360.0
