"""LapSimLab attitude aero and its force application to the sprung body."""

from dataclasses import dataclass
from functools import lru_cache
import math

from ._vendor.lapsim.aero import ModalAeroModel, QuadraticAeroModel, read_aero_coefficients

from .resources import INPUT_DATA, source_path

MODAL_FILE = INPUT_DATA / "modal_aero.json"


@lru_cache(maxsize=1)
def modal_defaults():
    if MODAL_FILE.is_file():
        return read_aero_coefficients(MODAL_FILE)
    return QuadraticAeroModel.coefficient_defaults | {"CL0": -.5, "CD0": .4}


def aero_settings(config, folder):
    source = read_aero_coefficients(source_path(folder, config["aero_file"])) if "aero_file" in config else {}
    raw = config.get("aero", {})
    if not isinstance(raw, dict) or not isinstance(raw.get("coefficients", {}), dict):
        raise ValueError("Aero settings and coefficients must be configuration objects")
    mode = raw.get("model", "quadratic" if "aero" in config or source else "modal")
    if mode not in ("modal", "quadratic") or type(raw.get("enabled", True)) is not bool:
        raise ValueError("Aero model must be modal or quadratic, with a boolean enabled setting")
    base = (modal_defaults() if mode == "modal" else
            QuadraticAeroModel.coefficient_defaults | {"CL0": -2.4, "CD0": 1.8})
    return {
        "model": mode, "enabled": True, **raw,
        "coefficients": base | source | raw.get("coefficients", {}),
    }


@dataclass(frozen=True)
class Loads:
    downforce: float
    drag: float
    fx: float
    fy: float
    roll: float
    pitch: float
    yaw: float
    cop_x: float
    cop_y: float
    cop_z: float
    cl: float
    cd: float

    @property
    def sprung_forces(self):
        return (-self.downforce, self.roll, self.pitch)


ZERO = Loads(*(0.,) * 12)


class VehicleAero:
    def __init__(self, settings, front, rear, track, cg_height):
        self.mode = settings["model"]
        self.enabled = settings["enabled"]
        self.cg_height = cg_height
        self.axle_midpoint = (front - rear) / 2.
        coefficients = settings["coefficients"]
        if self.mode == "modal":
            if any(type(v) not in (int, float) or not math.isfinite(v) for v in coefficients.values()):
                raise ValueError("Modal aero coefficients must be finite numbers")
            if coefficients["rho"] <= 0. or coefficients["area"] <= 0. or not 0 <= coefficients["front_balance"] <= 1:
                raise ValueError("Aero density and area must be positive and front balance must be 0–1")
            self.modal = ModalAeroModel.from_coefficients(coefficients, wheelbase=front + rear, track=track)
        else:
            rho, area, self.cl, self.cd = (coefficients[key] for key in ("rho", "area", "CL0", "CD0"))
            if not all(type(value) in (int, float) and math.isfinite(value)
                       for value in (rho, area, self.cl, self.cd)) or min(rho, area) <= 0. or self.cd < 0.:
                raise ValueError("Quadratic aero requires positive density and area, finite CL and nonnegative CD")
            self.dynamic_pressure_area_factor = .5 * rho * area
            reference_forces = {name: float(settings[name]) for name in ("reference_downforce_n", "reference_drag_n")
                                if name in settings}
            if reference_forces or "reference_speed_kmh" in settings:
                speed = float(settings.get("reference_speed_kmh", 72.)) / 3.6
                if (not math.isfinite(speed) or speed <= 0. or
                        any(not math.isfinite(force) or force < 0. for force in reference_forces.values())):
                    raise ValueError("Quadratic aero requires positive reference speed and nonnegative forces")
                pressure_area = self.dynamic_pressure_area_factor * speed**2
                default_pressure_area = self.dynamic_pressure_area_factor * 20.**2
                self.cl = -reference_forces.get("reference_downforce_n", -self.cl * default_pressure_area) / pressure_area
                self.cd = reference_forces.get("reference_drag_n", self.cd * default_pressure_area) / pressure_area

    def loads(self, u, v, heave, roll, pitch):
        speed = math.hypot(u, v)
        if not self.enabled or speed == 0.:
            return ZERO
        if self.mode == "quadratic":
            pressure_area = self.dynamic_pressure_area_factor * speed**2
            drag = self.cd * pressure_area
            return Loads(-self.cl * pressure_area, drag, -drag * u / speed, -drag * v / speed,
                         0., 0., 0., 0., 0., self.cg_height + heave, self.cl, self.cd)
        state = self.modal.calculate_from_modal(speed, heave, pitch, roll)
        down = state["F_down"]
        drag = max(0., state["F_drag"])
        fx, fy = -drag * u / speed, -drag * v / speed
        x, y = state["COP_x"] + self.axle_midpoint, state["COP_y"]
        # Use the modeled lateral and longitudinal CoP at the current attitude.
        # Cop_z is the mount height from the reference road, adjusted for pitch/roll.
        z = self.modal.cop_z - self.cg_height + x * math.sin(pitch) + y * math.sin(roll)
        return Loads(down, drag, fx, fy, -y * down - z * fy, -x * down - z * fx, x * fy - y * fx,
                     x, y, self.cg_height + heave + z, state["CL"], state["CD"])
