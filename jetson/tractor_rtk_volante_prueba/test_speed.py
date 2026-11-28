"""Modelo de pulsos del firmware nuevo; no valida mecánica ni comunicación real."""
import math
import unittest
from control_core import Controller, Settings, FIRMWARE_MAX_SHAFT_RATE


class PulseModel:
    """800 pulsos/vuelta, 3:1, inicio 100 pps, máximo 400, rampa 200 pps²."""
    rad_per_pulse = 2 * math.pi / 2400

    def __init__(self, position):
        self.position = round(position / self.rad_per_pulse)
        self.target = self.position
        self.speed = 100.0
        self.direction = 0
        self.elapsed = 0.0

    @property
    def radians(self):
        return self.position * self.rad_per_pulse

    def advance(self, command, dt):
        self.target = round(command / self.rad_per_pulse)
        self.elapsed += dt
        while self.target != self.position:
            remaining = self.target - self.position
            direction = 1 if remaining > 0 else -1
            if direction != self.direction:
                self.speed = 100.0
                self.direction = direction
            speed = min(math.sqrt(self.speed**2 + 400), 400,
                        math.sqrt(100**2 + 400 * abs(remaining)))
            interval = math.ceil(1e6 / speed) / 1e6 + .0001
            if self.elapsed < interval:
                return
            self.elapsed -= interval
            self.position += direction
            self.speed = speed
        # Al detenerse, el siguiente movimiento comienza a 100 pps.
        self.elapsed = 0.0
        self.speed = 100.0
        self.direction = 0


class SpeedTests(unittest.TestCase):
    def test_parameter_validation_and_old_rate_available(self):
        self.assertEqual(Settings().max_shaft_rate, .50)
        self.assertEqual(Settings(max_shaft_rate=.15).max_shaft_rate, .15)
        self.assertAlmostEqual(FIRMWARE_MAX_SHAFT_RATE, math.pi / 3)
        for rate in (0, -.1, float('nan'), float('inf'), True, '0.5', 1.1):
            with self.subTest(rate=rate), self.assertRaises(ValueError):
                Settings(max_shaft_rate=rate)

    def test_faster_ramp_with_pulses_delayed_encoder_and_reversal(self):
        # Control 5 Hz, publicación de encoder 10 Hz con 100 ms de retardo.
        # Simulación del movimiento normal: excluye holgura y ajustes finales.
        for sign in (-1, 1):
            c = Controller(Settings(track_actuator=True, use_learned_range=True))
            plant = PulseModel(.055)
            c.set_goal(5, sign)
            command = plant.radians
            previous_sample = plant.radians
            max_error = 0.0
            for i in range(400):
                now = 10 + i * .2
                if i == 125:
                    c.set_goal(5, -sign)
                c.set_pose(0, 0, 0, now)
                c.set_quality(4, now)
                c.set_state(previous_sample, False, False, now - .1)
                if c.last_target is not None:
                    max_error = max(max_error, abs(c.last_target - previous_sample))
                decision = c.tick(now)
                self.assertIsNotNone(decision.plan, (sign, now, decision.status))
                if decision.target is not None:
                    command = decision.target
                plant.advance(command, .1)
                previous_sample = plant.radians
                plant.advance(command, .1)
            self.assertLess(max_error, .30)
            self.assertLess(abs(plant.radians - decision.plan.shaft_rad), .03)

    def test_stalled_encoder_still_cancels_without_relaxing_guard(self):
        c = Controller(Settings(track_actuator=True))
        self.assertEqual(c.cfg.max_tracking_error_rad, .30)
        c.set_goal(5, 1)
        for i in range(20):
            now = 10 + i * .2
            c.set_pose(0, 0, 0, now)
            c.set_quality(4, now)
            c.set_state(.055, False, False, now)
            decision = c.tick(now)
            if c.goal is None:
                self.assertIn('no sigue la consigna', decision.status)
                self.assertEqual(decision.target, .055)
                self.assertTrue(decision.hold)
                break
        else:
            self.fail('No se canceló la meta con el volante inmóvil.')


if __name__ == '__main__':
    unittest.main()
