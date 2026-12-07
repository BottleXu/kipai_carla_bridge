"""Shared NPC / Traffic Manager parameter helpers (no Qt, used by bridge Traffic and carla_gui)."""

EXCLUDED_ROLE_NAMES = frozenset({
    'ego_vehicle',
    'guest_vehicle',
    'autoware_display_ego',
    'hero',
})
EXCLUDED_ROLE_PREFIXES = (
    'teleop_vehicle_',
    'autoware_display_',
)

# Absolute target for TM set_desired_speed (km/h; TM treats this like speed_limit units).
SPEED_KMH_MIN = 0.0
SPEED_KMH_MAX = 120.0
SPEED_KMH_DEFAULT = 40.0

DISTANCE_DEFAULT = 2.5
DISTANCE_MIN = 0.0
DISTANCE_MAX = 20.0

BEHAVIOR_SLIDERS = (
    ('distance', '차간거리', DISTANCE_MIN, DISTANCE_MAX, 0.1, 1, ' m'),
    ('ignore_lights', '신호 무시', 0.0, 100.0, 1.0, 0, ' %'),
    ('ignore_vehicles', '차량 무시', 0.0, 100.0, 1.0, 0, ' %'),
    ('ignore_walkers', '보행자 무시', 0.0, 100.0, 1.0, 0, ' %'),
)

DEFAULT_BEHAVIOR = {
    'speed_kmh': SPEED_KMH_DEFAULT,
    'distance': DISTANCE_DEFAULT,
    'auto_lane_change': True,
    'ignore_lights': 0.0,
    'ignore_vehicles': 0.0,
    'ignore_walkers': 0.0,
}


def kmh_to_mps(kmh):
    return float(kmh) / 3.6


def mps_to_kmh(mps):
    return float(mps) * 3.6


def format_speed_kmh(kmh):
    return '{:.0f} km/h'.format(float(kmh))


def is_excluded_role(role_name, ego_role_name=None):
    if not role_name:
        return False
    if ego_role_name and role_name == ego_role_name:
        return True
    if role_name in EXCLUDED_ROLE_NAMES:
        return True
    return any(role_name.startswith(prefix) for prefix in EXCLUDED_ROLE_PREFIXES)


def is_npc_vehicle(role_name, type_id='', ego_role_name=None):
    """True if a vehicle is Traffic Manager NPC traffic (role_name 'autopilot')."""
    if type_id and not type_id.startswith('vehicle.'):
        return False
    if is_excluded_role(role_name, ego_role_name):
        return False
    return role_name == 'autopilot'


def behavior_to_tm_kwargs(settings):
    out = dict(DEFAULT_BEHAVIOR)
    out.update(settings or {})
    # Accept legacy speed_ui only if speed_kmh was not provided (old GUI sessions).
    if 'speed_kmh' not in (settings or {}) and 'speed_ui' in (settings or {}):
        out['speed_kmh'] = SPEED_KMH_DEFAULT
    speed_kmh = max(SPEED_KMH_MIN, min(SPEED_KMH_MAX, float(out['speed_kmh'])))
    return {
        'speed_kmh': speed_kmh,
        'distance': float(out['distance']),
        'auto_lane_change': bool(out['auto_lane_change']),
        'ignore_lights': float(out['ignore_lights']),
        'ignore_vehicles': float(out['ignore_vehicles']),
        'ignore_walkers': float(out['ignore_walkers']),
    }
