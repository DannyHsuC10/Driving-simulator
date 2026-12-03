"""Project and result handling shared by the desktop workbench."""

import csv
from copy import deepcopy
from dataclasses import dataclass
import json
import math
from pathlib import Path
from shutil import copy2
from tempfile import TemporaryDirectory

from ._vendor.suspension.project import open_project, with_supported_channels

from .aero_setup import aero_settings
from .model import SLIP_CONTROL_DEFAULTS, Vehicle14DOF, hydraulic_defaults, slip_control_settings
from .resources import source_path


SOURCE_KEYS = ("tire_file", "motor_envelope")


@dataclass
class Profile:
    path: Path
    vehicle: dict
    suspension: dict

    @classmethod
    def load(cls, path):
        path = Path(path).resolve()
        vehicle = json.loads(path.read_text(encoding="utf-8-sig"))
        vehicle.pop("rolling_resistance_coefficient", None)
        old_radius = vehicle.pop("rolling_radius_m", None)
        if "free_radius_m" not in vehicle:
            vehicle["free_radius_m"] = old_radius if old_radius is not None else Vehicle14DOF(path).radius
        vehicle.pop("brake_model", None)
        vehicle.pop("brake_leverage", None)
        vehicle["hydraulic_brake"] = hydraulic_defaults() | vehicle.get("hydraulic_brake", {})
        for key in SLIP_CONTROL_DEFAULTS:
            vehicle[key] = slip_control_settings(vehicle, key)
        suspension, _ = open_project(source_path(path.parent, vehicle["suspension_project"]))
        for key in SOURCE_KEYS:
            if key in vehicle:
                vehicle[key] = str(source_path(path.parent, vehicle[key]))
        vehicle["aero"] = aero_settings(vehicle, path.parent)
        vehicle.pop("aero_file", None)
        return cls(path, vehicle, suspension)

    def save(self, folder):
        folder = Path(folder).resolve()
        if folder.exists():
            raise FileExistsError(f"資料夾已存在：{folder}")
        folder.parent.mkdir(parents=True, exist_ok=True)
        config = deepcopy(self.vehicle)
        config["suspension_project"] = "suspension.json"
        with TemporaryDirectory(prefix=".profile-", dir=folder.parent) as staging:
            staged = Path(staging) / "profile"
            staged.mkdir()
            for key in SOURCE_KEYS:
                source = source_path(self.path.parent, config[key])
                relative = Path("data") / key / source.name
                target = staged / relative
                target.parent.mkdir(parents=True, exist_ok=True)
                copy2(source, target)
                config[key] = relative.as_posix()
            for name, data in (("vehicle.json", config),
                               ("suspension.json", with_supported_channels(self.suspension))):
                (staged / name).write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                                          encoding="utf-8")
            Vehicle14DOF(staged / "vehicle.json")
            staged.rename(folder)
        return folder / "vehicle.json"


def number(value, label, *, minimum=None, maximum=None, integer=False):
    try:
        result = int(value) if integer else float(value)
    except (ValueError, TypeError) as exc:
        raise ValueError(f"{label}須輸入{'整數' if integer else '數字'}。") from exc
    if not math.isfinite(result):
        raise ValueError(f"{label}須為有限值。")
    if minimum is not None and result < minimum:
        raise ValueError(f"{label}須大於或等於 {minimum:g}。")
    if maximum is not None and result > maximum:
        raise ValueError(f"{label}須小於或等於 {maximum:g}。")
    return result


def write_csv(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
