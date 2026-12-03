"""Serve the LP03 browser viewer over loopback."""

import argparse
import csv
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
from pathlib import Path
import sys
import tarfile
from threading import Lock
from time import monotonic
from urllib.parse import parse_qs, urlsplit
from urllib.request import urlopen
import webbrowser

import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))

from Vehicle14DOFLab.driving_scene import road_markings
from Vehicle14DOFLab.manual_drive import ManualDrive
from Vehicle14DOFLab.model import Vehicle14DOF, default_desktop_config
from Vehicle14DOFLab.resources import DEFAULT_TRACK
from Vehicle14DOFLab.track import DEFAULT_TRACK_WIDTH_M, Track
from Vehicle14DOFLab.vehicle_stl import STL_DIRECTORY, triangles
from Vehicle14DOFLab._vendor.suspension.project import CORNERS
from live_session import CHANNELS, LiveSession, pack_row
from live_tires import LiveTires
from vehicle_settings import VehicleSetup, fields

OPEN_CAR = ROOT / "open_car"
DEMO_CONFIG = OPEN_CAR / "vehicle.json"
DEMO_TRACK = OPEN_CAR / "fsae_A_2025.csv"
LOCAL_CONFIG = ROOT / "local_car" / "vehicle.json"
THREE_VERSION = "0.187.0"
THREE_SHA256 = "ff540832ded0cfe919764d24a3d88f3e2a05f23303f876423e4f893841e90728"
THREE_FILES = (
    "build/three.module.js", "build/three.core.js",
    "examples/jsm/objects/Sky.js", "examples/jsm/lights/SunLight.js",
    "examples/jsm/lights/SunLightShadow.js", "examples/jsm/loaders/STLLoader.js",
)
def three_files():
    cache = ROOT / ".cache" / f"three-{THREE_VERSION}.tgz"
    cache.parent.mkdir(exist_ok=True)
    archive = cache.read_bytes() if cache.is_file() else None
    if archive is None or hashlib.sha256(archive).hexdigest() != THREE_SHA256:
        print(f"下載 Three.js {THREE_VERSION}…", flush=True)
        with urlopen(f"https://registry.npmjs.org/three/-/three-{THREE_VERSION}.tgz", timeout=30) as response:
            archive = response.read(16 * 1024 * 1024)
        if hashlib.sha256(archive).hexdigest() != THREE_SHA256:
            raise ValueError("Three.js 下載內容的 SHA-256 不符")
        cache.write_bytes(archive)
    with tarfile.open(fileobj=io.BytesIO(archive), mode="r:gz") as package:
        return {
            f"/three/{name}": (
                "text/plain" if name == "LICENSE" else "text/javascript",
                package.extractfile(f"package/{name}").read(),
            )
            for name in (*THREE_FILES, "LICENSE")
        }


def read_replay(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if missing := set(CHANNELS).difference(reader.fieldnames or ()):
            raise ValueError(f"遙測缺少欄位：{', '.join(sorted(missing))}")
        frames = [pack_row(row) for row in reader]
    if len(frames) < 2 or not all(math.isfinite(value) for row in frames for value in row):
        raise ValueError("回放需要至少兩筆有效遙測")
    if any(first[0] >= second[0] for first, second in zip(frames, frames[1:])):
        raise ValueError("回放的時間戳記須嚴格遞增")
    return frames


def demo_replay(vehicle, track):
    """Animate one lap along the centerline using generated telemetry."""
    speed = 10.
    points = np.vstack((track.xy, track.xy[0]))
    vectors = np.diff(points, axis=0)
    distances = np.r_[0., np.cumsum(np.linalg.norm(vectors, axis=1))]
    samples = np.linspace(0., distances[-1], math.ceil(distances[-1] / speed * 30) + 1)
    x, y = [np.interp(samples, distances, axis) for axis in points.T]
    segments = np.minimum(np.searchsorted(distances, samples, side="right") - 1, len(vectors) - 1)
    heading = np.degrees(np.arctan2(vectors[segments, 1], vectors[segments, 0]))
    row = ManualDrive(vehicle).rows[0].copy()
    frames = []
    for distance, px, py, yaw in zip(samples, x, y, heading):
        row.update(time_s=distance / speed, x_m=px, y_m=py, yaw_deg=yaw, speed_mps=speed)
        for corner, radius in zip(CORNERS, vehicle.free_radii):
            row[f"{corner}_wheel_spin_rad"] = distance / radius
        frames.append(pack_row(row))
    return frames


def mesh_assets(vehicle, directory):
    files = tuple(directory.glob("*.stl"))
    assets = {}
    extents = []
    for name in ("body", *(f"wheel_{corner.lower()}" for corner in CORNERS)):
        matches = [file for file in files if file.stem.lower().endswith(name)]
        if len(matches) != 1:
            raise ValueError(f"{directory} 須包含一個以 {name}.stl 結尾的檔案")
        path = matches[0]
        assets[f"/mesh/{name}.stl"] = ("model/stl", path.read_bytes())
        if name != "body":
            vertices = triangles(path)
            extents.append((vertices.min(axis=(0, 1)), vertices.max(axis=(0, 1))))
    lower, upper = np.moveaxis(np.asarray(extents), 1, 0)
    hubs = (lower + upper) / 2
    front, rear = hubs[:2, 0].mean(), hubs[2:, 0].mean()
    ground = lower[:, 2].min()
    reference = [front - (front - rear) * vehicle.wheel_x[0] / vehicle.wheelbase,
                 hubs[:, 1].mean(), ground + vehicle.height]
    return assets, {"reference": reference, "stlHubs": hubs.tolist()}


def scene_assets(vehicle, track, mesh_dir=None):
    assets, mesh = mesh_assets(vehicle, mesh_dir) if mesh_dir else ({}, None)
    axles = np.column_stack((vehicle.wheel_x, vehicle.wheel_y))
    centerline = np.vstack((track.xy, track.xy[0]))
    left, right, _ = road_markings(centerline, track.half_width * 2)
    return assets, {
        "channels": CHANNELS, "corners": CORNERS,
        "mesh": mesh, "axles": axles.tolist(),
        "radii": vehicle.free_radii.tolist(), "cgHeight": vehicle.height,
        "track": {"left": left.round(5).tolist(), "right": right.round(5).tolist(),
                  "center": centerline.round(5).tolist()},
    }


def json_asset(data):
    return "application/json", json.dumps(data, separators=(",", ":"), allow_nan=False).encode()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    disable_nagle_algorithm = True
    timeout = 5

    def route(self, path):
        profile, slash, rest = path[1:].partition("/")
        if profile in ("open-car", "local-car", "custom"):
            return self.server.profiles.get(profile), f"/{rest}" if slash else "/"
        return next(iter(self.server.profiles.values())), path

    def send_asset(self, asset):
        kind, body = asset
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def redirect(self, location, status=302):
        self.send_response(status)
        self.send_header("Location", location)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_GET(self):
        request = urlsplit(self.path)
        path = request.path
        if path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
            return
        if path in ("/local-car", "/local-car/") and not self.server.load_local_profile():
            self.redirect("/")
            return
        profile, path = self.route(path)
        if profile is None:
            self.send_error(404)
            return
        if path == "/" and not request.path.endswith("/"):
            self.redirect(request.path + "/", status=308)
            return
        assets, live = profile
        if path == "/live-stream" and live:
            client = parse_qs(request.query).get("client", [""])[0]
            if not 1 <= len(client) <= 64 or self.headers.get("Host") != self.local_host:
                self.send_error(400)
                return
            self.stream_states(live, client)
            return
        asset = assets.get(path) or self.server.assets.get(path)
        if asset is None:
            self.send_error(404)
            return
        self.send_asset(asset)

    @property
    def local_host(self):
        return f"127.0.0.1:{self.server.server_port}"

    def stream_states(self, live, client):
        self.close_connection = True
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        previous_row = previous_state = None
        heartbeat = 0.
        try:
            while not live.closed.is_set():
                loop, rows, state = live.observe(client)
                now = monotonic()
                if rows[-1] is not previous_row or state != previous_state:
                    _, body = json_asset(live.snapshot(rows, state))
                    self.wfile.write(b"data: " + body + b"\n\n")
                    previous_row, previous_state = rows[-1], state
                    heartbeat = now
                elif now - heartbeat > .5:
                    self.wfile.write(b": heartbeat\n\n")
                    heartbeat = now
                loop.wait_for_sample(previous_row, .10)
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass

    def do_POST(self):
        profile, path = self.route(urlsplit(self.path).path)
        if path != "/live" or profile is None or profile[1] is None:
            self.send_error(404)
            return
        expected_host = self.local_host
        if (self.headers.get("Host") != expected_host
                or self.headers.get("Origin") != f"http://{expected_host}"
                or self.headers.get("X-LP03-Control") != "1"):
            self.send_error(403)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 1 <= length <= 4096:
                raise ValueError("控制資料長度錯誤")
            message = json.loads(self.rfile.read(length))
            if not isinstance(message, dict):
                raise ValueError("控制資料格式錯誤")
            result = profile[1].exchange(message)
        except (ValueError, TimeoutError):
            self.send_error(400)
            return
        self.send_asset(json_asset(result))

    def log_message(self, *_args):
        pass


def build_profile(args, config, replay, *, desktop=False, session_factory=LiveSession):
    config = config.resolve()
    settings = json.loads(config.read_text(encoding="utf-8-sig"))
    default_track = DEFAULT_TRACK if desktop else DEMO_TRACK
    track_path = args.track or config.parent / settings.get("track_file", default_track)
    mesh_path = settings.get("stl_directory", STL_DIRECTORY if desktop else None)
    mesh_dir = args.mesh_dir or (config.parent / mesh_path if mesh_path is not None else None)
    vehicle = Vehicle14DOF(config)
    if args.live:
        vehicle.tires = LiveTires(vehicle.tires)
    track = Track.from_csv(track_path, width=args.width)
    assets, scene = scene_assets(vehicle, track, mesh_dir)
    scene["label"] = f"{track_path.stem} · {args.width:g} m"
    scene["mode"] = "live" if args.live else "replay"
    scene["config"] = config.name
    live = None
    if args.live:
        scene["setup"] = fields()
        live = session_factory(vehicle, track, args.step, VehicleSetup(config))
    else:
        assets["/replay.json"] = json_asset(replay if replay is not None else demo_replay(vehicle, track))
    return assets, scene, live


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--replay", type=Path)
    mode.add_argument("--live", action="store_true")
    parser.add_argument("--track", type=Path)
    parser.add_argument("--width", type=float, default=DEFAULT_TRACK_WIDTH_M)
    profile = parser.add_mutually_exclusive_group()
    profile.add_argument("--config", type=Path)
    profile.add_argument("--demo", action="store_true", help="use the public demo profile")
    parser.add_argument("--mesh-dir", type=Path, help="directory containing the body and four wheel STL files")
    parser.add_argument("--step", type=float, default=.005, help="live solver integration step in seconds")
    parser.add_argument("--port", type=int, help="loopback port (default: replay 8765, live 8766)")
    parser.add_argument("--no-open", action="store_true")
    args = parser.parse_args()

    replay = read_replay(args.replay) if args.replay else None
    assets = three_files()
    for url, name, kind in (
        ("/", "index.html", "text/html; charset=utf-8"),
        ("/viewer.js", "viewer.js", "text/javascript"),
        ("/live-transport.js", "live-transport.js", "text/javascript"),
        ("/vehicle-settings.js", "vehicle-settings.js", "text/javascript"),
        ("/golden-hour.js", "golden-hour.js", "text/javascript"),
        ("/style.css", "style.css", "text/css"),
    ):
        assets[url] = kind, (ROOT / name).read_bytes()
    port = args.port if args.port is not None else (8766 if args.live else 8765)
    with ThreadingHTTPServer(("127.0.0.1", port), Handler) as server:
        server.assets = assets
        server.profiles = {}
        local_lock = Lock()
        local_config = None
        if not args.demo and args.config is None:
            candidate = LOCAL_CONFIG if LOCAL_CONFIG.exists() else default_desktop_config()
            if candidate.is_file():
                local_config = candidate
        default_key = "custom" if args.config else "open-car"
        default_name = "Custom Car" if args.config else "Open Car"
        options = [{"label": default_name, "path": f"/{default_key}/"}]
        if local_config is not None:
            options.append({"label": "Local Car", "path": "/local-car/"})

        def publish_profile(key, profile_assets, scene, live):
            profile_assets["/scene.json"] = json_asset(scene | {"profile": f"/{key}/", "profiles": options})
            server.profiles[key] = profile_assets, live

        def load_local_profile():
            nonlocal local_config
            with local_lock:
                if local_config is None:
                    return False
                if "local-car" not in server.profiles:
                    try:
                        profile = build_profile(args, local_config, replay, desktop=local_config != LOCAL_CONFIG)
                    except (OSError, ValueError, ArithmeticError, TypeError, KeyError, RuntimeError) as error:
                        print(f"無法載入本地車輛：{error}", flush=True)
                        local_config = None
                        options.pop()
                        publish_profile(default_key, *default_profile)
                        return False
                    publish_profile("local-car", *profile)
                return True

        server.load_local_profile = load_local_profile
        try:
            default_profile = build_profile(args, args.config or DEMO_CONFIG, replay)
            publish_profile(default_key, *default_profile)

            url = f"http://127.0.0.1:{server.server_port}/"
            print(f"LP03 {'live' if args.live else 'replay'} {url}", flush=True)
            if not args.no_open:
                webbrowser.open(url)
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            with local_lock:
                local_config = None
                for _, live in server.profiles.values():
                    if live:
                        live.close()


if __name__ == "__main__":
    main()
