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
from threading import Event, Lock, Thread
from time import monotonic
from urllib.parse import parse_qs, urlsplit
from urllib.request import urlopen
import webbrowser

import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))

from Vehicle14DOFLab.driving_scene import road_markings
from Vehicle14DOFLab.manual_drive import DRIVE_KEYS, ManualDrive
from Vehicle14DOFLab.model import Vehicle14DOF
from Vehicle14DOFLab.track import DEFAULT_TRACK_WIDTH_M, Track
from Vehicle14DOFLab.vehicle_stl import triangles
from Vehicle14DOFLab._vendor.suspension.project import CORNERS
from live_drive import LiveDriveLoop, NEUTRAL_GAMEPAD
from live_tires import LiveTires
from vehicle_settings import DRIVE_RESPONSE_DEFAULTS, VehicleSetup, display_values, fields

OPEN_CAR = ROOT / "open_car"
DEMO_CONFIG = OPEN_CAR / "vehicle.json"
DEMO_TRACK = OPEN_CAR / "demo_track.csv"
THREE_VERSION = "0.187.0"
THREE_SHA256 = "ff540832ded0cfe919764d24a3d88f3e2a05f23303f876423e4f893841e90728"
THREE_FILES = (
    "build/three.module.js", "build/three.core.js",
    "examples/jsm/objects/Sky.js", "examples/jsm/lights/SunLight.js",
    "examples/jsm/lights/SunLightShadow.js", "examples/jsm/loaders/STLLoader.js",
)
CHANNELS = (
    "time_s", "x_m", "y_m", "yaw_deg", "heave_mm", "pitch_deg", "roll_deg",
    "speed_mps", "throttle", "brake",
    *(f"{corner}_{key}" for corner in CORNERS
      for key in ("wheel_travel_mm", "steer_deg", "wheel_spin_rad", "fz_n")),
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
        return {f"/three/{name}": ("text/javascript", package.extractfile(f"package/{name}").read())
                for name in THREE_FILES}


def pack_row(row):
    return [round(float(row[key]), 6) for key in CHANNELS]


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


class LiveSession:
    """Own the desktop solver lifecycle and release input when the tab disconnects."""

    def __init__(self, vehicle, track, step, setup):
        self.vehicle, self.track, self.step = vehicle, track, step
        self.setup = setup
        self.revision = 0
        self.lock = Lock()
        self.closed = Event()
        self.client = None
        self.last_seen = 0.
        self.running = False
        self.input_stale = False
        self.loop = self.new_loop()
        self.watchdog = Thread(target=self.watch_connection, daemon=True)
        self.watchdog.start()

    def new_loop(self):
        return LiveDriveLoop(self.new_drive(self.vehicle, self.setup.config))

    def new_drive(self, vehicle, config):
        response = {key: config[key] for key in DRIVE_RESPONSE_DEFAULTS}
        return ManualDrive(vehicle, track=self.track, step=self.step, **response)

    def observe(self, client):
        with self.lock:
            loop = self.loop
            rows = loop.drive.rows[-2:]
            state = (self.client not in (None, client), self.running and loop.error is None,
                     str(loop.error) if loop.error else None, self.revision)
        return loop, rows, state

    @staticmethod
    def snapshot(rows, state):
        occupied, running, error, revision = state
        return {"occupied": occupied, "running": running, "error": error, "revision": revision,
                "frames": [pack_row(row) for row in rows]}

    def watch_connection(self):
        while not self.closed.wait(.1):
            with self.lock:
                age = monotonic() - self.last_seen
                if self.client and self.running:
                    if age > .35 and not self.input_stale:
                        self.loop.set_input(())
                        self.input_stale = True
                    if age > 1.5:
                        self.loop.pause()
                        self.running = False
                if self.client and age > 1.5:
                    self.client = None

    def exchange(self, message):
        client = message.get("client")
        action = message.get("action")
        keys = message.get("keys")
        gamepad = message.get("gamepad", NEUTRAL_GAMEPAD)
        if (not isinstance(client, str) or not 1 <= len(client) <= 64
                or action not in (None, "start", "pause", "reset", "open_setup", "apply_setup")
                or not isinstance(keys, list) or len(keys) > len(DRIVE_KEYS)
                or any(not isinstance(key, str) or key not in DRIVE_KEYS for key in keys)):
            raise ValueError("控制資料格式錯誤")
        if (not isinstance(gamepad, (list, tuple)) or len(gamepad) != 3
                or any(type(value) not in (int, float) or not low <= value <= 1.
                       for value, low in zip(gamepad, (-1., 0., 0.)))):
            raise ValueError("手把資料格式錯誤")
        gamepad = tuple(gamepad)
        setup_result = None
        with self.lock:
            occupied = self.client not in (None, client)
            if not occupied:
                self.client = client
                self.last_seen = monotonic()
                self.input_stale = False
                if self.loop.error is not None:
                    self.running = False
                if action == "reset":
                    self.loop.close()
                    self.loop = self.new_loop()
                    self.running = False
                    self.revision += 1
                elif action in ("open_setup", "apply_setup"):
                    setup_result = self.edit_setup(action, message.get("values"))
                elif action == "pause" and self.running:
                    self.loop.pause()
                    self.running = False
                elif action == "start" and not self.running and self.loop.error is None:
                    self.loop.set_input(keys, gamepad)
                    self.loop.resume()
                    self.running = True
                elif self.running:
                    self.loop.set_input(keys, gamepad)
            rows = self.loop.drive.rows[-2:]
            state = (occupied, self.running and self.loop.error is None,
                     str(self.loop.error) if self.loop.error else None, self.revision)
        result = self.snapshot(rows, state)
        if action in ("open_setup", "apply_setup"):
            result["setup"] = setup_result if not occupied else {"error": "另一個分頁正在控制。"}
        return result

    def edit_setup(self, action, values):
        if action == "open_setup":
            was_running = self.running
            if was_running:
                self.loop.pause()
                self.running = False
            return {"values": display_values(self.setup.config), "wasRunning": was_running}
        if self.running:
            return {"error": "請暫停試駕後再套用。"}
        try:
            vehicle, updated = self.setup.build(values)
            drive = self.new_drive(vehicle, updated)
        except (ValueError, ArithmeticError, OSError, RuntimeError, TypeError) as error:
            return {"error": f"無法套用車輛設定。{error}"}
        self.loop.close()
        self.loop = LiveDriveLoop(drive)
        self.vehicle = vehicle
        self.setup.config = updated
        self.revision += 1
        return {"values": display_values(updated)}

    def close(self):
        self.closed.set()
        self.watchdog.join()
        with self.lock:
            self.loop.close()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    disable_nagle_algorithm = True
    timeout = 5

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

    def do_GET(self):
        request = urlsplit(self.path)
        path = request.path
        if path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
            return
        if path == "/live-stream" and self.server.live:
            client = parse_qs(request.query).get("client", [""])[0]
            if not 1 <= len(client) <= 64 or self.headers.get("Host") != self.local_host:
                self.send_error(400)
                return
            self.stream_states(client)
            return
        asset = self.server.assets.get(path)
        if asset is None:
            self.send_error(404)
            return
        self.send_asset(asset)

    @property
    def local_host(self):
        return f"127.0.0.1:{self.server.server_port}"

    def stream_states(self, client):
        live = self.server.live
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
        if self.path != "/live" or self.server.live is None:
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
            result = self.server.live.exchange(message)
        except (ValueError, TimeoutError):
            self.send_error(400)
            return
        self.send_asset(json_asset(result))

    def log_message(self, *_args):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--replay", type=Path)
    mode.add_argument("--live", action="store_true")
    parser.add_argument("--track", type=Path, default=DEMO_TRACK)
    parser.add_argument("--width", type=float, default=DEFAULT_TRACK_WIDTH_M)
    parser.add_argument("--config", type=Path, default=DEMO_CONFIG)
    parser.add_argument("--mesh-dir", type=Path, help="directory containing the body and four wheel STL files")
    parser.add_argument("--step", type=float, default=.005, help="live solver integration step in seconds")
    parser.add_argument("--port", type=int, help="loopback port (default: replay 8765, live 8766)")
    parser.add_argument("--no-open", action="store_true")
    args = parser.parse_args()

    config = args.config.resolve()
    vehicle = Vehicle14DOF(config)
    if args.live:
        vehicle.tires = LiveTires(vehicle.tires)
    track = Track.from_csv(args.track, width=args.width)
    assets, scene = scene_assets(vehicle, track, args.mesh_dir)
    assets.update(three_files())
    scene["label"] = f"{args.track.stem} · {args.width:g} m"
    scene["mode"] = "live" if args.live else "replay"
    scene["config"] = config.name
    if args.live:
        scene["setup"] = fields()
    assets["/scene.json"] = json_asset(scene)
    if not args.live:
        frames = read_replay(args.replay) if args.replay else demo_replay(vehicle, track)
        assets["/replay.json"] = json_asset(frames)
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
        server.live = LiveSession(vehicle, track, args.step, VehicleSetup(config.resolve())) if args.live else None
        url = f"http://127.0.0.1:{server.server_port}/"
        print(f"LP03 {scene['mode']} {url}", flush=True)
        if not args.no_open:
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            if server.live:
                server.live.close()


if __name__ == "__main__":
    main()
