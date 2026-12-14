import pytest
import yaml

import vehicle_config as vc


def put(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data))


@pytest.fixture
def cars(tmp_path, monkeypatch):
    monkeypatch.setattr(vc, "vehicles_dir", lambda: tmp_path)
    monkeypatch.delenv(vc.ENV, raising=False)
    patch = {
        "front_left": [1.5, 0.6, 0],
        "front_right": [1.5, -0.6, 0],
        "rear_left": [0, 0.58, 0],
        "rear_right": [0, -0.58, 0],
    }
    put(
        tmp_path / "old/model.yaml",
        {
            "tyre": {"radius": 0.2, "width": 0.19},
            "steering": {"rack_max_travel": 0.06},
            "hardpoints": {c: {"contact_patch": p} for c, p in patch.items()},
        },
    )
    put(tmp_path / "old/setup.yaml", {"steering": {"actuator": {"max_position": 9500}}, "tyre": {"radius": 0.205}})
    put(tmp_path / "old/calibration/steering.yaml", {"steering": {"actuator": {"max_position": 9000}}})
    put(tmp_path / "test_car/setup.yaml", {"inherits": "old", "tyre": {"width": 0.2}, "geometry": {"wheelbase": 1.55}})
    return tmp_path


def test_setup_beats_model(cars):
    car = vc.load("old")
    assert car["tyre.radius"] == 0.205
    assert car.source("tyre.radius") == "old/setup.yaml"
    assert car["tyre.width"] == 0.19


def test_calibration_beats_setup(cars):
    car = vc.load("old")
    assert car["steering.actuator.max_position"] == 9000
    assert car.source("steering.actuator.max_position") == "old/calibration/steering.yaml"


def test_derived_geometry(cars):
    car = vc.load("old")
    assert car["geometry.wheelbase"] == pytest.approx(1.5)
    assert car["geometry.track_front"] == pytest.approx(1.2)
    assert car.source("geometry.wheelbase") == "derived from hardpoints"


def test_inherits_keeps_own_setup(cars):
    car = vc.load("test_car")
    assert [label for label, _ in car.layers] == [
        "old/model.yaml",
        "old/setup.yaml",
        "old/calibration/steering.yaml",
        "test_car/setup.yaml",
    ]
    assert car["tyre.width"] == 0.2
    assert car["tyre.radius"] == 0.205
    assert car["geometry.wheelbase"] == 1.55
    assert car.source("geometry.wheelbase") == "test_car/setup.yaml"


def test_new_model_keeps_setup(cars):
    vc.write_layer("old", "model", {"tyre": {"radius": 0.21, "width": 0.18}}, vehicles=cars)
    car = vc.load("old")
    assert car["tyre.radius"] == 0.205
    assert car["tyre.width"] == 0.18
    assert ("tyre.radius", "old/model.yaml", 0.21, "old/setup.yaml", 0.205) in car.overrides()


def test_tools_cannot_write_setup(cars):
    for layer in ("setup", "setup.yaml", "../old/setup.yaml", "calibration/../setup.yaml"):
        with pytest.raises(vc.VehicleError):
            vc.write_layer("old", layer, {}, vehicles=cars)


def test_picked_from_env(cars, monkeypatch):
    with pytest.raises(vc.VehicleError):
        vc.load()
    monkeypatch.setenv(vc.ENV, "Test_Car")
    assert vc.load().name == "test_car"
    with pytest.raises(vc.VehicleError):
        vc.load("nope")


def test_node_params(cars):
    car = vc.load("old")
    params, missing = car.node_params("n", {"n": {"max_position": "steering.actuator.max_position", "x": "no.such"}})
    assert params == {"max_position": 9000}
    assert missing == ["no.such"]


def test_inherits_loop(cars):
    put(cars / "a/setup.yaml", {"inherits": "b"})
    put(cars / "b/setup.yaml", {"inherits": "a"})
    with pytest.raises(vc.VehicleError):
        vc.load("a")
