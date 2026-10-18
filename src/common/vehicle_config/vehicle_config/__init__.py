"""per car parameters, later layers win

model.yaml          design data
setup.yaml          measured on the car
calibration/*.yaml  calibration results
"""

import copy
import math
import os
from pathlib import Path

import yaml

ENV = "QUTMS_VEHICLE"
PACKAGE = "vehicle_config"
_MISSING = object()


class VehicleError(RuntimeError):
    pass


def package_dir():
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

        try:
            return Path(get_package_share_directory(PACKAGE))
        except PackageNotFoundError:
            pass
    except ImportError:
        pass
    return Path(__file__).resolve().parent.parent


def vehicles_dir():
    return package_dir() / "vehicles"


def available():
    d = vehicles_dir()
    return sorted(p.name for p in d.iterdir() if p.is_dir() and (p / "setup.yaml").exists()) if d.exists() else []


def resolve_name(name=None):
    name = (name or os.environ.get(ENV, "")).strip().lower()
    cars = available()
    if not name:
        raise VehicleError(f"no vehicle picked, set {ENV} or pass vehicle:=<name>, one of {cars}")
    if name not in cars:
        raise VehicleError(f"unknown vehicle '{name}', one of {cars}")
    return name


def _read(path):
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise VehicleError(f"{path} must hold a mapping")
    return data


def _flatten(d, prefix=""):
    out = {}
    for k, v in d.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict) and v:
            out.update(_flatten(v, key + "."))
        else:
            out[key] = v
    return out


def _set(d, key, value):
    *path, last = key.split(".")
    for p in path:
        d = d.setdefault(p, {})
    d[last] = value


def _layers(name, seen=()):
    if name in seen:
        raise VehicleError(f"inherits loop: {' -> '.join(seen + (name,))}")
    car = vehicles_dir() / name
    if not (car / "setup.yaml").exists():
        raise VehicleError(f"unknown vehicle '{name}', one of {available()}")
    setup = _read(car / "setup.yaml")
    parent = setup.pop("inherits", None)
    layers = list(_layers(str(parent).lower(), seen + (name,))) if parent else []
    if (car / "model.yaml").exists():
        layers.append((f"{name}/model.yaml", _read(car / "model.yaml")))
    layers.append((f"{name}/setup.yaml", setup))
    cal = car / "calibration"
    if cal.is_dir():
        for f in sorted(cal.glob("*.yaml")):
            layers.append((f"{name}/calibration/{f.name}", _read(f)))
    return layers


def _derived(values):
    hp = values.get("hardpoints", {})
    try:
        fl, fr = hp["front_left"]["contact_patch"], hp["front_right"]["contact_patch"]
        rl, rr = hp["rear_left"]["contact_patch"], hp["rear_right"]["contact_patch"]
    except (KeyError, TypeError):
        return {}
    out = {
        "geometry.wheelbase": 0.5 * (fl[0] + fr[0]) - 0.5 * (rl[0] + rr[0]),
        "geometry.track_front": fl[1] - fr[1],
        "geometry.track_rear": rl[1] - rr[1],
    }
    return {k: round(v, 6) for k, v in out.items()}


class Vehicle:
    def __init__(self, name):
        self.name = name
        self.layers = _layers(name)
        self.values = {}
        self.sources = {}
        for label, data in self.layers:
            for key, value in _flatten(data).items():
                for k in [k for k in self.sources if k.startswith(key + ".")]:
                    del self.sources[k]
                self.sources[key] = label
            _merge(self.values, data)
        for key, value in _derived(self.values).items():
            if self.get(key, None) is None:
                _set(self.values, key, value)
                self.sources[key] = "derived from hardpoints"

    def get(self, key, default=_MISSING):
        d = self.values
        for p in key.split("."):
            if not isinstance(d, dict) or p not in d:
                if default is _MISSING:
                    raise KeyError(f"{self.name} has no '{key}'")
                return default
            d = d[p]
        return d

    __getitem__ = get

    def source(self, key):
        return self.sources.get(key) or next((s for k, s in self.sources.items() if k.startswith(key + ".")), None)

    def overrides(self):
        out = []
        below = {}
        lower = {}
        for label, data in self.layers:
            flat = _flatten(data)
            for key, value in flat.items():
                if key in below and not _same(below[key], value):
                    out.append((key, lower[key], below[key], label, value))
            for key, value in flat.items():
                below[key], lower[key] = value, label
        return out

    def node_params(self, node, mapping=None):
        mapping = (mapping or node_params_map()).get(node, {})
        params, missing = {}, []
        for param, key in mapping.items():
            value = self.get(key, None)
            if value is None:
                missing.append(key)
            else:
                params[param] = value
        return params, missing


def _merge(a, b):
    for k, v in b.items():
        if isinstance(v, dict) and isinstance(a.get(k), dict) and v:
            _merge(a[k], v)
        else:
            a[k] = copy.deepcopy(v)


def _same(a, b):
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-12)
    return a == b


def node_params_map():
    return _read(package_dir() / "node_params.yaml")


def load(name=None):
    return Vehicle(resolve_name(name))


def source_vehicles_dir():
    here = Path(__file__).resolve().parent.parent / "vehicles"
    if here.is_dir() and (here.parent / "setup.py").exists():
        return here
    for f in vehicles_dir().glob("*/setup.yaml"):
        real = f.resolve()
        if real != f.absolute():
            return real.parent.parent
    raise VehicleError("can't find the vehicles folder in the source tree, pass it in")


def write_layer(name, layer, data, header="", vehicles=None):
    layer = layer if layer.endswith(".yaml") else layer + ".yaml"
    if not (layer == "model.yaml" or (layer.startswith("calibration/") and layer.count("/") == 1)):
        raise VehicleError(f"tools can only write model.yaml or calibration/*.yaml, not {layer}")
    car = Path(vehicles or source_vehicles_dir()) / name
    if not (car / "setup.yaml").exists():
        raise VehicleError(f"no vehicle folder at {car}")
    path = car / layer
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w") as f:
        if header:
            f.write("".join(f"# {line}\n" if line else "#\n" for line in header.splitlines()))
        yaml.safe_dump(data, f, sort_keys=False)
    return path
