"""Live driving state shared by the local server and browser physics worker."""

from threading import Event, Lock, Thread
from time import monotonic

from Vehicle14DOFLab._vendor.suspension.project import CORNERS
from Vehicle14DOFLab.manual_drive import DRIVE_KEYS, ManualDrive
from live_drive import LiveDriveLoop, NEUTRAL_GAMEPAD
from vehicle_settings import DRIVER_INPUT_DEFAULTS, display_values


CHANNELS = (
    "time_s", "x_m", "y_m", "yaw_deg", "heave_mm", "pitch_deg", "roll_deg",
    "speed_mps", "throttle", "brake",
    *(f"{corner}_{key}" for corner in CORNERS
      for key in ("wheel_travel_mm", "steer_deg", "wheel_spin_rad", "fz_n")),
)


def pack_row(row):
    return [round(float(row[key]), 6) for key in CHANNELS]


class LiveSession:
    """Manage controls, vehicle setup, and telemetry for a live drive."""

    def __init__(self, vehicle, track, step, setup, *, loop_factory=LiveDriveLoop, watch_connection=True):
        self.vehicle, self.track, self.step = vehicle, track, step
        self.setup = setup
        self.loop_factory = loop_factory
        self.revision = 0
        self.lock = Lock()
        self.closed = Event()
        self.client = None
        self.last_seen = 0.
        self.running = False
        self.input_stale = False
        self.loop = self.new_loop()
        self.watchdog = None
        if watch_connection:
            self.watchdog = Thread(target=self.watch_connection, daemon=True)
            self.watchdog.start()

    def new_loop(self):
        return self.loop_factory(self.new_drive(self.vehicle, self.setup.config))

    def new_drive(self, vehicle, config):
        driver_inputs = {key: config[key] for key in DRIVER_INPUT_DEFAULTS}
        return ManualDrive(vehicle, track=self.track, step=self.step, **driver_inputs)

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
            raise ValueError("Invalid control input.")
        if (not isinstance(gamepad, (list, tuple)) or len(gamepad) != 3
                or any(type(value) not in (int, float) or not low <= value <= 1.
                       for value, low in zip(gamepad, (-1., 0., 0.)))):
            raise ValueError("Invalid controller input.")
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
            result["setup"] = setup_result if not occupied else {"error": "Another tab is controlling the car."}
        return result

    def edit_setup(self, action, values):
        if action == "open_setup":
            was_running = self.running
            if was_running:
                self.loop.pause()
                self.running = False
            return {"values": display_values(self.setup.config), "wasRunning": was_running}
        if self.running:
            return {"error": "Pause the drive before applying changes."}
        try:
            vehicle, updated = self.setup.build(values)
            drive = self.new_drive(vehicle, updated)
        except (ValueError, ArithmeticError, OSError, RuntimeError, TypeError) as error:
            return {"error": f"Could not apply vehicle settings. {error}"}
        self.loop.close()
        self.loop = self.loop_factory(drive)
        self.vehicle = vehicle
        self.setup.config = updated
        self.revision += 1
        return {"values": display_values(updated)}

    def close(self):
        self.closed.set()
        if self.watchdog is not None:
            self.watchdog.join()
        with self.lock:
            self.loop.close()
