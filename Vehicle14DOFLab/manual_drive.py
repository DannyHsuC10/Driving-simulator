"""Driver commands and time integration for a manual test drive."""

import math
from threading import Condition, Thread
from time import monotonic

import numpy as np

from .model import Controls, DOF, SLIP_REFERENCE_SPEED, flat_road


CONTROL_PERIOD = .02
DRIVE_KEYS = {
    "up": "throttle", "w": "throttle", "down": "brake", "s": "brake",
    "left": "left", "a": "left", "right": "right", "d": "right",
}
THROTTLE_RESPONSE_S = .40
BRAKE_RESPONSE_S = .30
STEER_RESPONSE_S = .40
MAX_STEER_RAD = math.radians(30.)


def approach(current, target, full_scale, response_s):
    if response_s == 0.:
        return target
    increment = (CONTROL_PERIOD * full_scale) / response_s
    return current + max(-increment, min(increment, target - current))


class ManualDrive:
    def __init__(self, vehicle, *, track=None, initial_speed=0., step=.005,
                 throttle_response_s=THROTTLE_RESPONSE_S, brake_response_s=BRAKE_RESPONSE_S,
                 steer_response_s=STEER_RESPONSE_S, quadratic_steering=False, quadratic_throttle=False):
        if not .0001 <= step <= CONTROL_PERIOD:
            raise ValueError("積分步長須介於 0.0001 和 0.02 秒。")
        if any(not math.isfinite(seconds) or seconds < 0.
               for seconds in (throttle_response_s, brake_response_s, steer_response_s)):
            raise ValueError("油門、煞車和轉向反應時間須為非負的有限值。")
        self.throttle_response_s = throttle_response_s
        self.brake_response_s = brake_response_s
        self.steer_response_s = steer_response_s
        self.quadratic_steering = quadratic_steering
        self.quadratic_throttle = quadratic_throttle
        self.vehicle = vehicle
        self.state = vehicle.initial_state(
            position=track.xy[0] if track is not None else (0., 0.),
            yaw=track.heading if track is not None else 0.,
            speed=initial_speed,
        )
        if not np.isfinite(self.state).all():
            raise ValueError("無法求得有限的車輛初始狀態。")
        self.substeps = math.ceil(CONTROL_PERIOD / step)
        self.time = self.distance = 0.
        self.controls = Controls()
        self.rows = [self.sample(self.state, self.controls, self.time, self.distance)]

    def sample(self, state, controls, time, distance):
        row = {
            "time_s": time, "distance_m": distance,
            "throttle": controls.throttle, "brake": controls.brake,
            "steer_command_deg": math.degrees(controls.steer_rad),
            **self.vehicle.evaluate(state, controls, flat_road(time), telemetry=True),
        }
        if not all(map(math.isfinite, row.values())):
            raise ValueError(f"車輛遙測在 {time:.2f} 秒出現非有限值。請縮短積分步長後重新試駕。")
        return row

    def release_pedals(self):
        self.controls = Controls(steer_rad=self.controls.steer_rad)

    def advance(self, keys):
        return self.commit(self.next_step(keys))

    def next_step(self, keys, gamepad=(0., 0., 0.)):
        actions = {DRIVE_KEYS.get(key.lower()) for key in keys}
        steer, throttle, brake = gamepad
        if "left" in actions or "right" in actions:
            steer = int("left" in actions) - int("right" in actions)
        throttle = 1. if "throttle" in actions else throttle
        brake = 1. if "brake" in actions else brake
        previous = self.controls
        smoothed = Controls(
            approach(previous.steer_rad, MAX_STEER_RAD * steer, MAX_STEER_RAD, self.steer_response_s),
            0. if brake else approach(previous.throttle, throttle, 1., self.throttle_response_s),
            approach(previous.brake, brake, 1., self.brake_response_s),
        )
        controls = smoothed
        if self.quadratic_steering or self.quadratic_throttle:
            # Shape the smoothed input without feeding the curve back into the ramp.
            steer_rad = smoothed.steer_rad
            if self.quadratic_steering:
                steer_rad *= abs(steer_rad / MAX_STEER_RAD)
            throttle_command = smoothed.throttle ** 2 if self.quadratic_throttle else smoothed.throttle
            controls = Controls(steer_rad, throttle_command, smoothed.brake)
        # Reuse the low-speed substep limit that resolves wheel spin at launch.
        substeps = self.substeps
        if math.hypot(*self.state[DOF:DOF + 2]) < 2. * SLIP_REFERENCE_SPEED:
            substeps = max(substeps, 8)
        if self.vehicle.abs_enabled and controls.brake > 0.:
            substeps = max(substeps, math.ceil(CONTROL_PERIOD / self.vehicle.abs_max_step))
        if self.vehicle.tcs_enabled and controls.throttle > 0.:
            substeps = max(substeps, math.ceil(CONTROL_PERIOD / self.vehicle.tcs_max_step))
        dt = CONTROL_PERIOD / substeps
        road = flat_road(self.time)
        evaluate = self.vehicle.evaluate
        state = self.state
        for _ in range(substeps):
            k1 = evaluate(state, controls, road)
            k2 = evaluate(state + dt / 2 * k1, controls, road)
            k3 = evaluate(state + dt / 2 * k2, controls, road)
            k4 = evaluate(state + dt * k3, controls, road)
            state = state + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        end_time = self.time + CONTROL_PERIOD
        if not np.isfinite(state).all():
            raise ValueError(f"車輛狀態在 {end_time:.2f} 秒失去數值穩定性。請縮短積分步長後重新試駕。")
        distance = self.distance + math.hypot(*(state[:2] - self.state[:2]))
        return state, smoothed, self.sample(state, controls, end_time, distance)

    def commit(self, step):
        self.state, self.controls, row = step
        self.time, self.distance = row["time_s"], row["distance_m"]
        self.rows.append(row)
        return row


class DriveLoop:
    """Integrate on a worker while the desktop consumes completed telemetry rows."""

    def __init__(self, drive):
        self.drive = drive
        self.error = None
        self._condition = Condition()
        self._running = self._closed = False
        self._generation = 0
        self._keys = frozenset()
        Thread(target=self._run, name="LP03 physics", daemon=True).start()

    def set_keys(self, keys):
        with self._condition:
            self._keys = frozenset(keys)

    def resume(self):
        with self._condition:
            self.error = None
            self._running = True
            self._condition.notify()

    def pause(self):
        with self._condition:
            self._running = False
            self._generation += 1
            self._keys = frozenset()
            self.drive.release_pedals()
            self._condition.notify()

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify()

    def _run(self):
        generation, deadline = -1, 0.
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._closed or self._running)
                if self._closed:
                    return
                if generation != self._generation:
                    generation = self._generation
                    deadline = monotonic() + CONTROL_PERIOD
                remaining = deadline - monotonic()
                if remaining > 0.:
                    self._condition.wait(remaining)
                    continue
                keys = self._keys
            try:
                step = self.drive.next_step(keys)
            except Exception as error:
                with self._condition:
                    if generation == self._generation and not self._closed:
                        self.error = error
                        self._running = False
                continue
            with self._condition:
                # Discard a step interrupted by pausing, saving, or restarting.
                if self._running and generation == self._generation and not self._closed:
                    self.drive.commit(step)
                    deadline = max(deadline + CONTROL_PERIOD, monotonic())
