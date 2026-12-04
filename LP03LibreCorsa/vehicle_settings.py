"""Editable browser setup fields backed by the desktop vehicle loader."""

from copy import deepcopy
import json
from math import isfinite
from pathlib import Path
from tempfile import TemporaryDirectory

from Vehicle14DOFLab.aero_setup import aero_settings
from Vehicle14DOFLab.manual_drive import BRAKE_RESPONSE_S, STEER_RESPONSE_S, THROTTLE_RESPONSE_S
from Vehicle14DOFLab.model import Vehicle14DOF, slip_control_settings
from Vehicle14DOFLab.resources import source_path
from live_tires import LiveTires


DRIVE_CURVE_DEFAULTS = {"quadratic_steering": False, "quadratic_throttle": False}
DRIVER_INPUT_DEFAULTS = {
    "throttle_response_s": THROTTLE_RESPONSE_S,
    "brake_response_s": BRAKE_RESPONSE_S,
    "steer_response_s": STEER_RESPONSE_S,
    **DRIVE_CURVE_DEFAULTS,
}


GROUPS = (
    ("Input Response (0 s disables smoothing)", (
        ("throttle_response_s", "Throttle (s)", 0, None, 1, 1),
        ("brake_response_s", "Brake (s)", 0, None, 1, 1),
        ("steer_response_s", "Steering (s)", 0, None, 1, 1),
        ("quadratic_steering", "Quadratic steering", None, None, 1, 0),
        ("quadratic_throttle", "Quadratic throttle", None, None, 1, 0),
    )),
    ("Tires", (
        ("tire_pressure_kpa", "Tire pressure (kPa)", 1, None, 1, 4),
        ("static_camber_deg", "Static camber (°)", -20, 20, 1, 4),
    )),
    ("Powertrain and Brakes", (
        ("dc_voltage", "DC bus voltage (V)", 1, None, 1, 1),
        ("gear_ratio", "Gear ratio", .01, None, 1, 1),
        ("front_brake_bias", "Front brake bias (%)", 0, 100, 100, 1),
        ("max_pedal_force_n", "Maximum pedal force (N)", 0, None, 1, 1),
    )),
    ("Driver Aids and Aerodynamics", (
        ("brake_abs.enabled", "Anti-lock braking (ABS)", None, None, 1, 0),
        ("drive_tcs.enabled", "Traction control (TCS)", None, None, 1, 0),
        ("aero.enabled", "Aerodynamics", None, None, 1, 0),
    )),
)


def fields():
    return [{"title": title, "fields": [
        dict(id=key, label=label, min=low, max=high, count=count)
        for key, label, low, high, _, count in items]}
        for title, items in GROUPS]


def display_values(config):
    values = {}
    for _, items in GROUPS:
        for key, _, _, _, scale, count in items:
            section, _, field = key.partition(".")
            value = config[section][field] if field else config[section]
            values[key] = [v * scale for v in value] if count == 4 else value if count == 0 else value * scale
    return values


def patched_config(config, values):
    if not isinstance(values, dict):
        raise ValueError("Vehicle setup is missing required fields.")
    values = {key: config[key] for key in DRIVE_CURVE_DEFAULTS} | values
    if values.keys() != display_values(config).keys():
        raise ValueError("Vehicle setup is missing required fields.")
    result = deepcopy(config)
    for _, items in GROUPS:
        for key, label, low, high, scale, count in items:
            value = values[key]
            section, _, field = key.partition(".")
            if count == 0:
                if type(value) is not bool:
                    raise ValueError(f"{label} must be on or off.")
                if field:
                    result[section][field] = value
                else:
                    result[key] = value
                continue
            numbers = value if count == 4 else [value]
            if (not isinstance(numbers, list) or len(numbers) != count
                    or any(type(v) not in (int, float) or not isfinite(v) or v < low
                           or (high is not None and v > high) for v in numbers)):
                raise ValueError(f"{label} is outside the allowed range.")
            result[key] = [v / scale for v in numbers] if count == 4 else value / scale
    return result


class VehicleSetup:
    def __init__(self, path):
        self.config = json.loads(path.read_text(encoding="utf-8-sig"))
        for key, default in DRIVER_INPUT_DEFAULTS.items():
            self.config.setdefault(key, default)
        self.config["aero"] = aero_settings(self.config, path.parent)
        self.config.pop("aero_file", None)
        for key in ("suspension_project", "tire_file", "motor_envelope"):
            self.config[key] = str(source_path(path.parent, self.config[key]))
        for key in ("brake_abs", "drive_tcs"):
            self.config[key] = slip_control_settings(self.config, key)

    def build(self, values):
        updated = patched_config(self.config, values)
        with TemporaryDirectory(prefix="lp03-setup-") as folder:
            path = Path(folder) / "vehicle.json"
            path.write_text(json.dumps(updated, allow_nan=False), encoding="utf-8")
            vehicle = Vehicle14DOF(path)
        vehicle.tires = LiveTires(vehicle.tires)
        return vehicle, updated
