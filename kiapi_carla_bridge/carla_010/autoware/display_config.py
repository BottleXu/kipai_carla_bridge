"""
Display config of the Autoware display node: display items on/off, the ego vehicle model, the CARLA
blueprint and color per object classification, and the drawing style (config/autoware/autoware_display.yaml).
"""

import yaml

from kiapi_carla_bridge.carla_010.teleoperation.display_config import _display, _section

# autoware_perception_msgs/ObjectClassification label -> config name
LABELS = ('unknown', 'car', 'truck', 'bus', 'trailer', 'motorcycle', 'bicycle', 'pedestrian', 'animal', 'hazard',
          'over_drivable', 'under_drivable')

DEFAULT_DISPLAY = {
    'ego': True,
    'ego_label': True,
    'ego_heading': False,
    'ego_trail': False,
    'object_actors': True,
    'object_box': True,
    'object_arrow': True,
    'object_label': False,
    'stationary_dim': True,
    'trajectory': True,
    'trajectory_velocity_color': True,
    'trajectory_stop_point': True,
    'trajectory_labels': False,
    'trajectory_bounds': False,
    'route_bounds': True,
}
# vehicle.kiapi.ioniq5: the rear axle (Autoware base_link) is 1.484 m behind the actor origin; width of
# the real ioniq5 (vehicle_info: wheel_tread 1.64 + 2 x overhang 0.128).
DEFAULT_EGO_MODEL = {'blueprint': 'vehicle.kiapi.ioniq5', 'offset_x': 1.484, 'width': 1.896, 'color': None}
# CARLA 0.10.0 has no two-wheelers: null draws the box only.
DEFAULT_OBJECT_MODELS = {
    'unknown': None, 'car': 'vehicle.lincoln.mkz', 'truck': 'vehicle.carlacola.actors',
    'bus': 'vehicle.fuso.mitsubishi', 'trailer': 'vehicle.carlacola.actors', 'motorcycle': None,
    'bicycle': None, 'pedestrian': 'walker.pedestrian.0015', 'animal': None, 'hazard': None,
    'over_drivable': None, 'under_drivable': None,
}
DEFAULT_OBJECT_COLORS = {
    'unknown': (200, 200, 200), 'car': (0, 200, 255), 'truck': (0, 128, 255), 'bus': (0, 128, 255),
    'trailer': (0, 128, 255), 'motorcycle': (255, 128, 255), 'bicycle': (255, 128, 255),
    'pedestrian': (255, 64, 64), 'animal': (255, 160, 0), 'hazard': (255, 255, 0),
    'over_drivable': (128, 255, 128), 'under_drivable': (128, 255, 128),
}
LINE_STYLES = ('solid', 'dashed', 'dotted')
# Debug drawing style per drawn item: thickness, arrow_size, length, height, dash, gap [m], color* r,g,b,
# line solid / dashed / dotted, factor (color scale of stationary objects). The trajectory velocity colors
# and the route bound color are the ones of the Autoware RViz config and the diffusion planner route marker.
DEFAULT_STYLE = {
    'text': {'color': (255, 255, 255)},
    'ego_heading': {'thickness': 0.15, 'arrow_size': 0.5, 'length': 5.0, 'color': (0, 255, 255)},
    'ego_trail': {'thickness': 0.1, 'color': (0, 255, 0), 'line': 'solid', 'dash': 1.0, 'gap': 1.0},
    'object_box': {'thickness': 0.1},
    'object_arrow': {'thickness': 0.1, 'arrow_size': 0.3},
    'stationary_dim': {'factor': 0.5},
    'trajectory': {'thickness': 0.15, 'color': (255, 255, 0), 'color_min': (63, 46, 227), 'color_mid': (32, 138, 174),
                   'color_max': (0, 230, 120), 'line': 'solid', 'dash': 1.0, 'gap': 1.0},
    'trajectory_bounds': {'thickness': 0.05, 'color': (255, 255, 255), 'line': 'solid', 'dash': 1.0, 'gap': 1.0},
    'trajectory_stop_point': {'thickness': 0.3, 'height': 2.0, 'color': (255, 0, 0)},
    'route_bounds': {'thickness': 0.15, 'color': (230, 166, 0), 'line': 'solid', 'dash': 1.0, 'gap': 1.0},
}


def label_name(label):
    return LABELS[label] if 0 <= label < len(LABELS) else 'unknown'


def _color(value):
    if isinstance(value, str):
        value = value.replace(',', ' ').split()
    rgb = tuple(int(v) for v in value)
    if len(rgb) != 3 or not all(0 <= v <= 255 for v in rgb):
        raise ValueError
    return rgb


def _per_label(section, defaults, warnings, what, convert):
    values = dict(defaults)
    for key, value in section.items():
        name = str(key).strip().lower()
        if name not in values:
            warnings.append("{} '{}' is unknown, ignored (known: {})".format(what, key, ', '.join(LABELS)))
            continue
        try:
            values[name] = convert(value)
        except (TypeError, ValueError):
            warnings.append('{} {}: invalid value {!r}, using {!r}'.format(what, name, value, values[name]))
    return values


def _blueprint(value):
    if value is None or str(value).strip().lower() in ('', 'null', 'none'):
        return None
    return str(value).strip()


def _line(value):
    line = str(value).strip().lower()
    if line not in LINE_STYLES:
        raise ValueError
    return line


def _positive(value):
    number = float(value)
    if isinstance(value, bool) or not number > 0.0:
        raise ValueError
    return number


def _factor(value):
    number = float(value)
    if isinstance(value, bool) or not 0.0 <= number <= 1.0:
        raise ValueError
    return number


STYLE_FIELDS = {'line': _line, 'factor': _factor}


def _style_field(field):
    return _color if field.startswith('color') else STYLE_FIELDS.get(field, _positive)


def _style(section, warnings):
    style = {item: dict(fields) for item, fields in DEFAULT_STYLE.items()}
    for item, fields in section.items():
        if item not in style:
            warnings.append("style item '{}' is unknown, ignored (known: {})".format(item, ', '.join(style)))
            continue
        if not isinstance(fields, dict):
            warnings.append('style.{} must be a mapping, got {!r}: ignored'.format(item, fields))
            continue
        for field, value in fields.items():
            if field not in style[item]:
                warnings.append("style.{}.{} is unknown, ignored (known: {})".format(
                    item, field, ', '.join(style[item])))
                continue
            try:
                style[item][field] = _style_field(field)(value)
            except (TypeError, ValueError):
                warnings.append('style.{}.{}: invalid value {!r}, using {!r}'.format(
                    item, field, value, style[item][field]))
    return style


class AutowareDisplayConfig:

    def __init__(self, data=None):
        data = data or {}
        if not isinstance(data, dict):
            raise ValueError('display config must be a mapping')
        self.warnings = []
        self.display = _display(_section(data, 'display'), self.warnings, DEFAULT_DISPLAY)

        self.ego_model = dict(DEFAULT_EGO_MODEL)
        self.ego_model.update(_section(data, 'ego_model'))
        if not _blueprint(self.ego_model['blueprint']):
            raise ValueError('ego_model.blueprint must be set')
        for key in ('offset_x', 'width'):
            try:
                self.ego_model[key] = float(self.ego_model[key])
            except (TypeError, ValueError):
                raise ValueError('ego_model.{} must be a number, got {!r}'.format(key, self.ego_model[key]))

        self.object_models = _per_label(_section(data, 'object_models'), DEFAULT_OBJECT_MODELS, self.warnings,
                                        'object_models', _blueprint)
        self.object_colors = _per_label(_section(data, 'object_colors'), DEFAULT_OBJECT_COLORS, self.warnings,
                                        'object_colors', _color)
        self.style = _style(_section(data, 'style'), self.warnings)

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as f:
            return cls(yaml.safe_load(f))

    def drop_unknown_blueprints(self, known):
        """ValueError if the ego blueprint is not in known; object blueprints not in known fall back to boxes."""
        if self.ego_model['blueprint'] not in known:
            raise ValueError("ego_model blueprint '{}' is not on the server".format(self.ego_model['blueprint']))
        for name, blueprint in self.object_models.items():
            if blueprint is not None and blueprint not in known:
                self.warnings.append("object_models {}: blueprint '{}' is not on the server, drawing the box "
                                     "only".format(name, blueprint))
                self.object_models[name] = None

    def display_text(self):
        return 'display on: {} | off: {}'.format(
            ', '.join(k for k, v in self.display.items() if v) or '-',
            ', '.join(k for k, v in self.display.items() if not v) or '-')

    def summary(self):
        model = self.ego_model
        return [self.display_text(),
                "ego model: '{}' (offset_x {}, width {}{})".format(
                    model['blueprint'], model['offset_x'], model['width'],
                    ', color {}'.format(model['color']) if model.get('color') else ''),
                'object models: {}'.format(', '.join(
                    '{} {}'.format(name, blueprint) for name, blueprint in self.object_models.items() if blueprint)
                    or 'boxes only')]
