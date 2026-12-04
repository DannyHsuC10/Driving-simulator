"""Build the standalone Open Car driving site for GitHub Pages."""

import argparse
from pathlib import Path
from shutil import copyfile
from types import SimpleNamespace
from zipfile import ZIP_DEFLATED, ZipFile

from serve import ROOT, build_profile, json_asset, three_files
from pages_physics import (
    DEFAULT_TRACK_WIDTH_M, OPEN_CAR_CONFIG, OPEN_CAR_STEP, browser_session,
)


def build(output):
    args = SimpleNamespace(live=True, track=None, mesh_dir=None,
                           width=DEFAULT_TRACK_WIDTH_M, step=OPEN_CAR_STEP)
    assets, scene, session = build_profile(args, OPEN_CAR_CONFIG, None,
                                           session_factory=browser_session)
    initial_frame = session.exchange({"client": "build", "keys": []})["frames"][0]
    session.close()
    scene.update(
        physics="browser", profile="./", profiles=[{"label": "Open Car", "path": "./"}],
        initialFrame=initial_frame,
    )
    assets["/scene.json"] = json_asset(scene)
    for url, (_, data) in (assets | three_files()).items():
        destination = output / url.lstrip("/")
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(data)
    for name in (
        "index.html", "style.css", "viewer.js", "golden-hour.js",
        "vehicle-settings.js", "pages-worker.js", "LICENSE-LibreCorsa",
    ):
        copyfile(ROOT / name, output / name)
    copyfile(ROOT.parent / "LICENSE", output / "LICENSE")

    lab = ROOT.parent / "Vehicle14DOFLab"
    with ZipFile(output / "physics.zip", "w", compression=ZIP_DEFLATED) as archive:
        for name in ("pages_physics", "live_session", "live_drive", "live_tires", "vehicle_settings"):
            path = ROOT / f"{name}.py"
            archive.write(path, path.relative_to(ROOT.parent).as_posix())
        for name in ("__init__", "aero_setup", "geometry_tables", "manual_drive", "model", "resources", "track"):
            path = lab / f"{name}.py"
            archive.write(path, path.relative_to(ROOT.parent).as_posix())
        for path in sorted((lab / "_vendor").rglob("*")):
            if path.suffix == ".py" or path.name == "LICENSE":
                archive.write(path, path.relative_to(ROOT.parent).as_posix())
        for name in ("vehicle.json", "suspension.json", "demo_tire.mf61",
                     "motor_speed_vs_torque.xlsx", "fsae_A_2025.csv"):
            path = OPEN_CAR_CONFIG.parent / name
            archive.write(path, path.relative_to(ROOT.parent).as_posix())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="directory for the generated GitHub Pages site")
    build(parser.parse_args().output)
