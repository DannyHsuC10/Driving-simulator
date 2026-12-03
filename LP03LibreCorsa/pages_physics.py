"""Run the live driving session inside a single browser worker."""

import json
from pathlib import Path

from Vehicle14DOFLab.manual_drive import CONTROL_PERIOD
from Vehicle14DOFLab.model import Vehicle14DOF
from Vehicle14DOFLab.track import DEFAULT_TRACK_WIDTH_M, Track
from live_drive import NEUTRAL_GAMEPAD
from live_session import LiveSession
from live_tires import LiveTires
from vehicle_settings import VehicleSetup

OPEN_CAR_CONFIG = Path(__file__).resolve().parent / "open_car" / "vehicle.json"
OPEN_CAR_STEP = .005


class BrowserDriveLoop:
    def __init__(self, drive):
        self.drive = drive
        self.error = None
        self.keys = ()
        self.gamepad = NEUTRAL_GAMEPAD

    def set_input(self, keys, gamepad):
        self.keys, self.gamepad = keys, gamepad

    def resume(self):
        # The JavaScript worker schedules steps.
        pass

    def pause(self):
        self.set_input((), NEUTRAL_GAMEPAD)
        self.drive.release_pedals()

    def close(self):
        self.pause()

    def advance(self):
        try:
            self.drive.commit(self.drive.next_step(self.keys, self.gamepad))
            del self.drive.rows[:-2]
        except Exception as error:
            self.error = error
            self.pause()


def browser_session(vehicle, track, step, setup):
    return LiveSession(vehicle, track, step, setup,
                       loop_factory=BrowserDriveLoop, watch_connection=False)


class BrowserPhysics:
    def __init__(self, path=OPEN_CAR_CONFIG, step=OPEN_CAR_STEP, width=DEFAULT_TRACK_WIDTH_M):
        settings = VehicleSetup(path)
        vehicle = Vehicle14DOF(path)
        vehicle.tires = LiveTires(vehicle.tires)
        track = Track.from_csv(path.parent / settings.config["track_file"], width=width)
        self.session = browser_session(vehicle, track, step, settings)
        self.period_ms = CONTROL_PERIOD * 1000

    def exchange(self, message_json):
        message = json.loads(message_json)
        message["client"] = "browser"
        state = self.session.exchange(message)
        setup = state.pop("setup", None)
        return json.dumps({"state": state, "setup": setup}, allow_nan=False)

    def advance(self):
        if self.session.running and self.session.loop.error is None:
            self.session.loop.advance()
        _, rows, state = self.session.observe("browser")
        return json.dumps(self.session.snapshot(rows, state), allow_nan=False)
