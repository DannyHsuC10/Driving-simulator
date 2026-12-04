"""Regression coverage for the live-only scalar contact calculation."""

import json
import unittest

import numpy as np

from serve import CHANNELS, DEMO_CONFIG, DEMO_TRACK, Track, Vehicle14DOF, demo_replay, scene_assets
from Vehicle14DOFLab.manual_drive import ManualDrive
from live_tires import LiveTires
from pages_physics import BrowserPhysics
from vehicle_settings import VehicleSetup, display_values


class LiveTireTests(unittest.TestCase):
    def test_public_aero_uses_constant_coefficients(self):
        setup = VehicleSetup(DEMO_CONFIG)
        values = display_values(setup.config)
        vehicle, _ = setup.build(values)
        at_72_kmh = vehicle.aero.loads(20., 0., 0., 0., 0.)
        at_36_kmh = vehicle.aero.loads(10., 0., -.02, .04, -.03)
        coefficients = setup.config["aero"]["coefficients"]
        pressure_area = .5 * coefficients["rho"] * coefficients["area"] * 20.**2
        expected = pressure_area * np.array([-coefficients["CL0"], coefficients["CD0"]])
        np.testing.assert_allclose([at_72_kmh.downforce, at_72_kmh.drag], expected)
        np.testing.assert_allclose([at_36_kmh.downforce, at_36_kmh.drag], expected / 4)
        self.assertEqual((at_72_kmh.cl, at_72_kmh.cd), (coefficients["CL0"], coefficients["CD0"]))

    def test_contact_matches_original_across_load_slip_and_camber(self):
        rng = np.random.default_rng(14)
        reference = Vehicle14DOF(DEMO_CONFIG).tires
        reference.pressure = reference.pressure * [0.9, 1.0, 1.1, 1.2]
        reference.contact = reference.contact.with_inputs(pressure=reference.pressure)
        optimized = LiveTires(reference)
        for _ in range(512):
            load = rng.uniform(0., 2800., 4)
            load[rng.random(4) < .15] = 0.
            forward = rng.uniform(-12., 37., 4)
            forward[rng.random(4) < .3] *= .1
            lateral = rng.uniform(-8., 8., 4)
            tread = forward + rng.uniform(-11., 11., 4)
            camber = rng.uniform(-.2, .2, 4)
            inputs = load, forward, lateral, tread, camber
            np.testing.assert_allclose(optimized.forces(*inputs), reference.forces(*inputs),
                                       rtol=2e-12, atol=2e-10)

    def test_driving_telemetry_matches_original_solver(self):
        track = Track.from_csv(DEMO_TRACK)
        reference = ManualDrive(Vehicle14DOF(DEMO_CONFIG), track=track)
        vehicle = Vehicle14DOF(DEMO_CONFIG)
        vehicle.tires = LiveTires(vehicle.tires)
        optimized = ManualDrive(vehicle, track=track)
        for keys, ticks in (({"w"}, 75), ({"w", "a"}, 35), ({"s"}, 55), ({"w", "d"}, 40)):
            for _ in range(ticks):
                reference.advance(keys)
                optimized.advance(keys)
        np.testing.assert_allclose(optimized.state, reference.state, rtol=1e-9, atol=2e-8)
        np.testing.assert_allclose([list(row.values()) for row in optimized.rows],
                                   [list(row.values()) for row in reference.rows], rtol=1e-8, atol=2e-7)

    def test_public_config_rebuilds_and_replays_without_stl(self):
        setup = VehicleSetup(DEMO_CONFIG)
        values = display_values(setup.config)
        self.assertNotIn("tire_pressure_kpa", values)
        self.assertNotIn("static_camber_deg", values)
        # An older setup form must not overwrite the profile's tire configuration.
        vehicle, updated = setup.build(values | {"tire_pressure_kpa": [60.] * 4,
                                                  "static_camber_deg": [-2.] * 4})
        np.testing.assert_array_equal(vehicle.tires.pressure, [55000.] * 4)
        np.testing.assert_array_equal(vehicle.camber, [0.] * 4)
        self.assertEqual(updated["tire_pressure_kpa"], setup.config["tire_pressure_kpa"])
        self.assertEqual(updated["static_camber_deg"], setup.config["static_camber_deg"])

        track = Track.from_csv(DEMO_TRACK)
        assets, scene = scene_assets(vehicle, track)
        self.assertEqual(assets, {})
        self.assertIsNone(scene["mesh"])
        frames = np.asarray(demo_replay(vehicle, track))
        self.assertEqual(frames.shape[1], len(CHANNELS))
        self.assertTrue(np.isfinite(frames).all())
        self.assertTrue(np.all(np.diff(frames[:, 0]) > 0))
        np.testing.assert_array_equal(frames[0, 1:3], frames[-1, 1:3])

    def test_browser_setup_applies_independent_quadratic_inputs(self):
        physics = BrowserPhysics()

        def exchange(action, *, keys=(), gamepad=(0., 0., 0.), values=None):
            return json.loads(physics.exchange(json.dumps(
                dict(action=action, keys=keys, gamepad=gamepad, values=values)
            )))

        def sample():
            row = json.loads(physics.advance())["frames"][-1]
            return tuple(row[CHANNELS.index(channel)] for channel in ("FL_steer_deg", "throttle", "brake"))

        values = exchange("open_setup")["setup"]["values"]
        self.assertFalse(values["quadratic_steering"])
        self.assertFalse(values["quadratic_throttle"])
        values.update(steer_response_s=0., throttle_response_s=0., brake_response_s=0.)
        for steering, throttle, expected in (
            (False, False, (-15., .5, 0.)),
            (True, False, (-7.5, .5, 0.)),
            (False, True, (-15., .25, 0.)),
            (True, True, (-7.5, .25, 0.)),
        ):
            values.update(quadratic_steering=steering, quadratic_throttle=throttle)
            applied = exchange("apply_setup", values=values)
            self.assertEqual(applied["setup"]["values"], values)
            exchange("start", gamepad=(-.5, .5, 0.))
            self.assertEqual(sample(), expected)
            exchange(None, gamepad=(1., 1., 0.))
            self.assertEqual(sample(), (30., 1., 0.))
            exchange(None, gamepad=(0., 1., .5))
            self.assertEqual(sample(), (0., 0., .5))
            exchange("pause")

        values.update(steer_response_s=.04, throttle_response_s=.04)
        exchange("apply_setup", values=values)
        exchange("start", keys=("a", "w"))
        self.assertEqual(sample(), (7.5, .25, 0.))
        self.assertEqual(sample(), (30., 1., 0.))
