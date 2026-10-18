import os
import tempfile

from launch.actions import DeclareLaunchArgument
from launch.logging import get_logger
from launch.substitution import Substitution
from launch.substitutions import EnvironmentVariable
import yaml

from . import ENV, load


def vehicle_arg():
    return DeclareLaunchArgument(
        "vehicle",
        default_value=EnvironmentVariable(ENV, default_value=""),
        description="car to load parameters for, defaults to QUTMS_VEHICLE",
    )


def vehicle_name(context):
    return context.launch_configurations.get("vehicle") or os.environ.get(ENV, "")


_cars = {}


def load_for(context):
    name = vehicle_name(context)
    if name not in _cars:
        car = load(name)
        get_logger("vehicle_config").info(f"vehicle {car.name}")
        _cars[name] = car
    return _cars[name]


class VehicleParams(Substitution):

    def __init__(self, node):
        super().__init__()
        self.node = node

    def describe(self):
        return f"VehicleParams('{self.node}')"

    def perform(self, context):
        car = load_for(context)
        params, missing = car.node_params(self.node)
        if missing:
            get_logger("vehicle_config").warning(f"{car.name} has no {missing} for {self.node}, using node defaults")
        fd, path = tempfile.mkstemp(prefix=f"{car.name}_{self.node}_", suffix=".yaml")
        with os.fdopen(fd, "w") as f:
            yaml.safe_dump({"/**": {"ros__parameters": params}}, f)
        return path


def xacro_args(context):
    car = load_for(context)
    params, missing = car.node_params("urdf")
    if missing:
        get_logger("vehicle_config").warning(f"{car.name} has no {missing} for the urdf, using xacro defaults")
    return {k: " ".join(str(x) for x in v) if isinstance(v, list) else str(v) for k, v in params.items()}
