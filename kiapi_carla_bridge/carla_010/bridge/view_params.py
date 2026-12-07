"""
View parameters of the spectator cameras (carla_simple_tracking_camera, teleoperation/teleop_display),
shared with carla_gui. No carla import: the GUI loads it before connecting.
"""

import math

# The 0.10 server clamps the spectator pitch to +-89 deg.
PITCH_LIMIT = 89.0
VIEW_DEFAULTS = {'chase_distance': 8.0, 'chase_height': 3.0, 'chase_pitch': -15.0, 'top_height': 50.0,
                 'view_yaw_offset': 0.0}
VIEW_NUMBERS = tuple(VIEW_DEFAULTS)


def view_param_error(name, value):
    """Why a value of a view parameter (chase_*, top_height, view_yaw_offset) is invalid, None if it is fine."""
    if name not in VIEW_NUMBERS:
        return None
    if isinstance(value, bool):
        return '{} must be a number, got {!r}'.format(name, value)
    try:
        number = float(value)
    except (TypeError, ValueError):
        return '{} must be a number, got {!r}'.format(name, value)
    if not math.isfinite(number):
        return '{} must be finite'.format(name)
    if name == 'chase_distance' and number < 0.0:
        return 'chase_distance must be >= 0'
    if name == 'top_height' and number <= 0.0:
        return 'top_height must be > 0'
    if name == 'chase_pitch' and abs(number) > PITCH_LIMIT:
        return 'chase_pitch must be within +-{} deg'.format(PITCH_LIMIT)
    return None
