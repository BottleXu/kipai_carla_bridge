"""Traffic-tab helpers for carla_gui (re-exports bridge traffic_params, no Qt).

Speed UI is an absolute target in km/h, passed straight to Traffic Manager set_desired_speed.
"""

from kiapi_carla_bridge.carla_010.bridge.traffic_params import (  # noqa: F401
    BEHAVIOR_SLIDERS,
    DEFAULT_BEHAVIOR,
    DISTANCE_DEFAULT,
    DISTANCE_MAX,
    DISTANCE_MIN,
    EXCLUDED_ROLE_NAMES,
    EXCLUDED_ROLE_PREFIXES,
    SPEED_KMH_DEFAULT,
    SPEED_KMH_MAX,
    SPEED_KMH_MIN,
    behavior_to_tm_kwargs,
    format_speed_kmh,
    is_excluded_role,
    is_npc_vehicle,
    kmh_to_mps,
    mps_to_kmh,
)
