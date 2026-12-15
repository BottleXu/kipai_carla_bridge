"""
Display config of the teleoperation display node: display items on/off, vehicle model per vehicle_id,
object models per detection type, and spectator pose per infra_id (config/teleoperation/teleop_display.yaml).
"""

import yaml

MAX_ID = 255

# display_info_msgs VehicleObject / InfraObject type -> config name (6-255 -> unknown)
OBJECT_TYPE_NAMES = {
    0: 'unknown',
    1: 'car',
    2: 'truck',
    3: 'bus',
    4: 'pedestrian',
    5: 'bicycle',
}
OBJECT_LABELS = ('unknown', 'car', 'truck', 'bus', 'pedestrian', 'bicycle')

DEFAULT_DISPLAY = {
    'vehicles': True,
    'vehicle_label': True,
    'vehicle_heading': True,
    'vehicle_path': True,
    'risk_range': True,
    'vehicle_objects': True,
    'infra_objects': True,
    'object_actors': True,
    'object_box': True,
    'object_arrow': True,
    'object_label': True,
    'infra_label': True,
    'infra_range': True,
}
DEFAULT_VEHICLE_MODEL = {'blueprint': 'vehicle.kiapi.ioniq5', 'offset_x': 0.0, 'color': None}
DEFAULT_INFRA_CAMERA = {'height': None, 'min_height': 20.0, 'yaw': 0.0, 'pitch': -89.9, 'offset': [0.0, 0.0]}
# car: list of candidates for size matching; others: one blueprint or null (box only).
DEFAULT_OBJECT_MODELS = {
    'unknown': None,
    'car': [
        'vehicle.kiapi.ioniq5',
        'vehicle.lincoln.mkz',
        'vehicle.mini.cooper',
        'vehicle.ue4.bmw.grantourer',
        'vehicle.dodge.charger',
        'vehicle.ue4.mercedes.ccc',
        'vehicle.nissan.patrol',
        'vehicle.ue4.ford.mustang',
    ],
    'truck': 'vehicle.carlacola.actors',
    'bus': 'vehicle.fuso.mitsubishi',
    'pedestrian': 'walker.pedestrian.0015',
    'bicycle': None,
}


def object_type_name(type_id):
    """uint8 type of display_info_msgs -> label; unknown for 6-255 and invalid values."""
    try:
        value = int(type_id)
    except (TypeError, ValueError):
        return 'unknown'
    return OBJECT_TYPE_NAMES.get(value, 'unknown')


def _section(data, name):
    value = data.get(name) or {}
    if not isinstance(value, dict):
        raise ValueError("'{}' must be a mapping".format(name))
    return value


def _entries(section, key, defaults, warnings, what):
    """{id: entry with the defaults filled in} of section[key]; invalid IDs are skipped with a warning."""
    entries = {}
    raw = section.get(key) or {}
    if not isinstance(raw, dict):
        raise ValueError("'{}' must be a mapping of IDs".format(key))
    for raw_id, entry in raw.items():
        try:
            entry_id = int(raw_id)
            if isinstance(raw_id, float) or str(entry_id) != str(raw_id).strip():
                raise ValueError
        except (TypeError, ValueError):
            warnings.append("{} ID '{}' is not an integer, ignored".format(what, raw_id))
            continue
        if not 0 <= entry_id <= MAX_ID:
            warnings.append('{} ID {} is out of range 0-{}, ignored'.format(what, entry_id, MAX_ID))
            continue
        if entry is not None and not isinstance(entry, dict):
            warnings.append('{} ID {}: entry must be a mapping, ignored'.format(what, entry_id))
            continue
        merged = dict(defaults)
        merged.update(entry or {})
        entries[entry_id] = merged
    return entries


def _display(section, warnings, defaults=None):
    display = dict(DEFAULT_DISPLAY if defaults is None else defaults)
    for key, value in section.items():
        if key not in display:
            warnings.append("display item '{}' is unknown, ignored (known: {})".format(key, ', '.join(display)))
        elif not isinstance(value, bool):
            warnings.append('display.{} must be true or false, got {!r}: using {}'.format(
                key, value, str(display[key]).lower()))
        else:
            display[key] = value
    return display


def _blueprint(value):
    if value is None or str(value).strip().lower() in ('', 'null', 'none'):
        return None
    return str(value).strip()


def _object_model(value, warnings, name):
    """One blueprint, null, or (for car) a list of blueprints."""
    if isinstance(value, list):
        blueprints = []
        for item in value:
            blueprint = _blueprint(item)
            if blueprint is None:
                warnings.append("object_models {}: list entry {!r} ignored".format(name, item))
            else:
                blueprints.append(blueprint)
        if name != 'car':
            warnings.append("object_models {}: a list is only used for car size matching; "
                            "using the first entry".format(name))
            return blueprints[0] if blueprints else None
        return blueprints or None
    return _blueprint(value)


def _object_models(section, warnings):
    models = dict(DEFAULT_OBJECT_MODELS)
    for key, value in section.items():
        name = str(key).strip().lower()
        if name not in models:
            warnings.append("object_models '{}' is unknown, ignored (known: {})".format(
                key, ', '.join(OBJECT_LABELS)))
            continue
        models[name] = _object_model(value, warnings, name)
    return models


class DisplayConfig:

    def __init__(self, data=None):
        data = data or {}
        if not isinstance(data, dict):
            raise ValueError('display config must be a mapping')
        self.warnings = []

        self.display = _display(_section(data, 'display'), self.warnings)

        models = _section(data, 'vehicle_models')
        self.default_model = dict(DEFAULT_VEHICLE_MODEL)
        self.default_model.update(models.get('default') or {})
        self.vehicle_models = _entries(models, 'vehicles', self.default_model, self.warnings, 'vehicle')

        self.object_models = _object_models(_section(data, 'object_models'), self.warnings)

        cameras = _section(data, 'infra_cameras')
        self.default_infra_camera = dict(DEFAULT_INFRA_CAMERA)
        self.default_infra_camera.update(cameras.get('default') or {})
        self.infra_cameras = _entries(cameras, 'infras', self.default_infra_camera, self.warnings, 'infra')

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as f:
            return cls(yaml.safe_load(f))

    def vehicle_model(self, vehicle_id):
        """Model of a vehicle_id: its entry if registered, the default model otherwise."""
        return self.vehicle_models.get(vehicle_id, self.default_model)

    def infra_camera(self, infra_id):
        return self.infra_cameras.get(infra_id, self.default_infra_camera)

    def object_blueprint(self, label):
        """Configured model for a type label: None, a string, or a list of car candidates."""
        return self.object_models.get(label)

    def drop_unknown_blueprints(self, known):
        """Registered models whose blueprint is not in known fall back to the default model;
        object blueprints not in known fall back to null (box only)."""
        for vehicle_id in sorted(self.vehicle_models):
            blueprint = self.vehicle_models[vehicle_id]['blueprint']
            if blueprint not in known:
                self.warnings.append("vehicle ID {}: blueprint '{}' is not on the server, using the default "
                                     "model '{}'".format(vehicle_id, blueprint, self.default_model['blueprint']))
                del self.vehicle_models[vehicle_id]

        for name in OBJECT_LABELS:
            model = self.object_models[name]
            if model is None:
                continue
            if isinstance(model, list):
                kept = [bp for bp in model if bp in known]
                for bp in model:
                    if bp not in known:
                        self.warnings.append("object_models {}: blueprint '{}' is not on the server, "
                                             "removed from the car list".format(name, bp))
                self.object_models[name] = kept or None
            elif model not in known:
                self.warnings.append("object_models {}: blueprint '{}' is not on the server, drawing the box "
                                     "only".format(name, model))
                self.object_models[name] = None

    def display_text(self):
        return 'display on: {} | off: {}'.format(
            ', '.join(k for k, v in self.display.items() if v) or '-',
            ', '.join(k for k, v in self.display.items() if not v) or '-')

    def summary(self):
        lines = [self.display_text(), "vehicle models: default '{}' (offset_x {})".format(
            self.default_model['blueprint'], float(self.default_model['offset_x']))]
        for vehicle_id in sorted(self.vehicle_models):
            model = self.vehicle_models[vehicle_id]
            lines.append("  vehicle {}: '{}' (offset_x {}{})".format(
                vehicle_id, model['blueprint'], float(model['offset_x']),
                ', color {}'.format(model['color']) if model.get('color') else ''))
        lines.append('object models: {}'.format(_object_models_text(self.object_models)))
        lines.append('infra cameras: default {}'.format(_camera_text(self.default_infra_camera)))
        for infra_id in sorted(self.infra_cameras):
            lines.append('  infra {}: {}'.format(infra_id, _camera_text(self.infra_cameras[infra_id])))
        return lines


def _object_models_text(models):
    parts = []
    for name in OBJECT_LABELS:
        model = models.get(name)
        if model is None:
            continue
        if isinstance(model, list):
            parts.append('{}[{}]'.format(name, len(model)))
        else:
            parts.append('{}={}'.format(name, model))
    return ', '.join(parts) or 'boxes only'


def _camera_text(camera):
    height = camera.get('height')
    return 'height {}, yaw {}, pitch {}, offset {}'.format(
        'auto (min {})'.format(camera.get('min_height')) if height is None else height,
        camera.get('yaw'), camera.get('pitch'), list(camera.get('offset') or [0.0, 0.0]))
