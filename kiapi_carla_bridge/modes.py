"""
Bridge mode of the config block ``mode`` (CARLA version independent).

The config keeps the settings of every option; the select keys pick one:
  mode.operation         own | attach | passive_attach | guest
  mode.transform         publish | subscribe | none
  mode.publish.select    direct | evaluate | gnss | osm_based_gnss | truth_utm | osm_based_truth
  mode.publish.evaluate.truth_source  direct | gnss | osm_based_gnss | truth_utm | osm_based_truth
                                      (evaluate only; map frame and truth pose of that publish mode)
  mode.subscribe.select  autoware | teleop
Only the selected blocks are read and validated.
"""

from collections import namedtuple

# operation -> (passive, attach)
OPERATION_MODES = {
    'own': (False, False),
    'attach': (False, True),
    'passive_attach': (True, True),
    'guest': (True, False),
}
TRANSFORM_MODES = ('publish', 'subscribe', 'none')
GNSS_PUBLISH_MODES = ('gnss', 'osm_based_gnss')
TRUTH_GEO_PUBLISH_MODES = ('truth_utm', 'osm_based_truth')
GEO_PUBLISH_MODES = GNSS_PUBLISH_MODES + TRUTH_GEO_PUBLISH_MODES
OSM_PUBLISH_MODES = ('osm_based_gnss', 'osm_based_truth')
PUBLISH_MODES = ('direct', 'evaluate') + GEO_PUBLISH_MODES
EVALUATE_TRUTH_SOURCES = ('direct',) + GEO_PUBLISH_MODES
ATTACH_SENSORS = ('spawn', 'existing')
SUBSCRIBE_SOURCES = ('autoware', 'teleop')
SUBSCRIBE_MAP_FRAMES = ('osm', 'utm', 'carla')

# Settings of each subscribe source: name -> (default, type)
SUBSCRIBE_SETTINGS = {
    'autoware': (('topic', '/localization/kinematic_state', str), ('map_frame', 'osm', str),
                 ('map_projector_info', '', str), ('grid_convergence', True, bool), ('offset_x', 0.0, float)),
    'teleop': (('topic', '/server/display_out', str), ('vehicle_id', 1, int), ('offset_x', 0.0, float),
               ('heading_offset_deg', 0.0, float), ('utm_origin', '', str)),
}

Modes = namedtuple('Modes', 'operation passive attach attach_sensors attach_timeout transform publish '
                            'evaluate_truth_source map_projector_info subscribe')
# source: SUBSCRIBE_SOURCES, settings: dict of SUBSCRIBE_SETTINGS[source]
Subscribe = namedtuple('Subscribe', 'source stale_timeout z_offset settings')


def to_bool(value):
    if isinstance(value, str):
        return value.strip().lower() in ('true', '1', 'yes', 'on')
    return bool(value)


def _choice(param, name, default, choices):
    value = str(param(name, default)).strip().lower()
    if value not in choices:
        raise ValueError('{} must be one of {}, got {!r}'.format(name, ' | '.join(choices), value))
    return value


def _typed(value, kind):
    if kind is bool:
        return to_bool(value)
    if kind is str:
        return str(value if value is not None else '').strip()
    return kind(value)


def resolve_modes(param):
    """
    Modes from the mode.* parameters; param(name, default) returns the parameter value (declaring it
    with the default if needed). ValueError for an invalid selection or a missing required value.
    """
    operation = _choice(param, 'mode.operation', 'own', tuple(OPERATION_MODES))
    passive, attach = OPERATION_MODES[operation]
    attach_sensors, attach_timeout = 'spawn', 0.0
    if attach:
        attach_sensors = _choice(param, 'mode.attach.sensors', 'spawn', ATTACH_SENSORS)
        attach_timeout = float(param('mode.attach.timeout', 30.0))

    transform = _choice(param, 'mode.transform', 'publish', TRANSFORM_MODES)
    publish, evaluate_truth_source, map_projector_info, subscribe = None, 'direct', '', None
    if transform == 'publish':
        publish = _choice(param, 'mode.publish.select', 'direct', PUBLISH_MODES)
        if publish == 'evaluate':
            # 'carla' was the old name of the CARLA world frame (direct).
            raw_source = str(param('mode.publish.evaluate.truth_source', 'direct')).strip().lower()
            if raw_source == 'carla':
                raw_source = 'direct'
            if raw_source not in EVALUATE_TRUTH_SOURCES:
                raise ValueError('mode.publish.evaluate.truth_source must be one of {}, got {!r}'.format(
                    ' | '.join(EVALUATE_TRUTH_SOURCES), raw_source))
            evaluate_truth_source = raw_source
        if publish in OSM_PUBLISH_MODES or (publish == 'evaluate' and evaluate_truth_source in OSM_PUBLISH_MODES):
            map_projector_info = _typed(param('mode.publish.map_projector_info', ''), str)
            if not map_projector_info:
                if publish == 'evaluate':
                    raise ValueError("mode.publish.evaluate.truth_source '{}' needs "
                                     'mode.publish.map_projector_info'.format(evaluate_truth_source))
                raise ValueError("mode.publish.select '{}' needs mode.publish.map_projector_info".format(publish))
        elif publish == 'evaluate':
            # Keep declaring the param so configs can list map_projector_info next to evaluate.
            map_projector_info = _typed(param('mode.publish.map_projector_info', ''), str)
    elif transform == 'subscribe':
        source = _choice(param, 'mode.subscribe.select', 'autoware', SUBSCRIBE_SOURCES)
        prefix = 'mode.subscribe.{}.'.format(source)
        settings = {name: _typed(param(prefix + name, default), kind)
                    for name, default, kind in SUBSCRIBE_SETTINGS[source]}
        if not settings['topic']:
            raise ValueError('{}topic is empty'.format(prefix))
        if source == 'autoware':
            settings['map_frame'] = settings['map_frame'].lower()
            if settings['map_frame'] not in SUBSCRIBE_MAP_FRAMES:
                raise ValueError('{}map_frame must be one of {}, got {!r}'.format(
                    prefix, ' | '.join(SUBSCRIBE_MAP_FRAMES), settings['map_frame']))
            if settings['map_frame'] == 'osm' and not settings['map_projector_info']:
                raise ValueError('{}map_frame osm needs {}map_projector_info'.format(prefix, prefix))
        subscribe = Subscribe(source, float(param('mode.subscribe.stale_timeout', 1.0)),
                              float(param('mode.subscribe.z_offset', 0.0)), settings)
    return Modes(operation, passive, attach, attach_sensors, attach_timeout, transform, publish,
                 evaluate_truth_source, map_projector_info, subscribe)


def describe(modes):
    """One line for the start log: the selected options and their settings."""
    text = 'operation {}'.format(modes.operation)
    if modes.attach:
        text += ' (sensors {}, timeout {:g} s)'.format(modes.attach_sensors, modes.attach_timeout)
    text += ', transform {}'.format(modes.transform)
    if modes.transform == 'publish':
        text += ' {}'.format(modes.publish)
        if modes.publish == 'evaluate':
            text += ' (truth_source {})'.format(modes.evaluate_truth_source)
    elif modes.transform == 'subscribe':
        s = modes.subscribe.settings
        detail = s['map_frame'] if modes.subscribe.source == 'autoware' else 'vehicle_id {}'.format(s['vehicle_id'])
        text += ' ({} {}, {}, offset_x {:g})'.format(modes.subscribe.source, s['topic'], detail, s['offset_x'])
    return text
