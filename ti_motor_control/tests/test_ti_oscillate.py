"""Test the host-side back-and-forth rotation controller offline."""

import contextlib
import io
import itertools
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from ti_motor import oscillate, ram


class FakeMotor:
    def __init__(self, counts_per_step_pos=4096, *, invert_encoder=False, fault_on_step=None, latched_fault_on_step=None):
        self.motor = "M1"
        self.counts = 0
        self.velocity_target = 0.0
        self.running = False
        self.fault = 0
        self.latched_fault = 0
        self.counts_per_step_pos = counts_per_step_pos
        self.invert_encoder = invert_encoder
        self.fault_on_step = fault_on_step
        self.latched_fault_on_step = latched_fault_on_step
        self.steps = 0
        self.velocity_history = []
        self.started = 0
        self.stopped = 0

    def set_velocity(self, hz):
        self.velocity_target = float(hz)
        self.velocity_history.append(self.velocity_target)

    def start(self):
        self.running = True
        self.started += 1

    def stop(self):
        self.running = False
        self.stopped += 1

    def get(self, field):
        if field == "faultMtrNow":
            return self.fault
        if field == "faultMtrUse":
            return self.latched_fault
        raise KeyError(field)

    def get_position(self, unit="turns"):
        assert unit == "counts"
        if self.running:
            self.steps += 1
            if self.fault_on_step is not None and self.steps >= self.fault_on_step:
                self.fault = 0x1000
            if self.latched_fault_on_step is not None and self.steps >= self.latched_fault_on_step:
                self.latched_fault = 0x0200
            if self.velocity_target != 0.0:
                sign = 1 if self.velocity_target > 0 else -1
                if self.invert_encoder:
                    sign = -sign
                self.counts = (self.counts + sign * self.counts_per_step_pos) % oscillate.COUNTS_PER_TURN
        return self.counts


class OscillateTests(unittest.TestCase):
    def test_unwrap_encoder_delta_across_boundary(self):
        self.assertEqual(oscillate.unwrap_encoder_delta(100, 32700), 168)
        self.assertEqual(oscillate.unwrap_encoder_delta(32700, 100), -168)

    def test_three_rotations_back_and_forth_with_positive_encoder(self):
        motor = FakeMotor(counts_per_step_pos=8192, invert_encoder=False)
        with patch.object(oscillate.time, "sleep"):
            result = oscillate.oscillate_rotations(
                motor, rotations=3.0, cycles=2, speed_hz=5.0, poll_s=0.01
            )
        self.assertEqual(result["completed_cycles"], 2)
        self.assertEqual(result["encoder_sign"], 1)
        self.assertEqual(motor.started, 1)
        self.assertEqual(motor.stopped, 1)
        self.assertEqual(motor.velocity_history, [5.0, -5.0, 5.0, -5.0])

    def test_three_rotations_back_and_forth_with_inverted_encoder(self):
        motor = FakeMotor(counts_per_step_pos=8192, invert_encoder=True)
        with patch.object(oscillate.time, "sleep"):
            result = oscillate.oscillate_rotations(
                motor, rotations=3.0, cycles=1, speed_hz=5.0, poll_s=0.01
            )
        self.assertEqual(result["completed_cycles"], 1)
        self.assertEqual(result["encoder_sign"], -1)
        self.assertEqual(motor.velocity_history, [5.0, -5.0])

    def test_latched_fault_in_faultMtrUse_aborts_immediately(self):
        motor = FakeMotor(counts_per_step_pos=8192, latched_fault_on_step=10)
        with patch.object(oscillate.time, "sleep"):
            with self.assertRaisesRegex(RuntimeError, "0x0200"):
                oscillate.oscillate_rotations(motor, rotations=3.0, cycles=1, speed_hz=5.0, poll_s=0.01)
        self.assertEqual(motor.stopped, 1)

    def test_erratic_speed_and_ramp_overshoot_still_oscillate_without_drift(self):
        class InertiaErraticMotor(FakeMotor):
            def __init__(self):
                super().__init__(counts_per_step_pos=0)
                self.actual_counts = 0
                self.current_step = 0
                self.turnaround_peaks = []

            def set_velocity(self, hz):
                if self.velocity_history:
                    self.turnaround_peaks.append(self.actual_counts / oscillate.COUNTS_PER_TURN)
                super().set_velocity(hz)

            def get_position(self, unit="turns"):
                if self.running:
                    self.steps += 1
                    # Simulate erratic motor speed (varying 2..25 Hz equiv) + inertial ramp lag on reversal.
                    desired = 1 if self.velocity_target > 0 else -1
                    erratic_mag = 1600 + ((self.steps * 1777) % 6400)
                    target_step = desired * erratic_mag
                    if self.current_step < target_step:
                        self.current_step = min(target_step, self.current_step + 2500)
                    elif self.current_step > target_step:
                        self.current_step = max(target_step, self.current_step - 2500)
                    self.actual_counts += self.current_step
                    self.counts = self.actual_counts % oscillate.COUNTS_PER_TURN
                return self.counts

        motor = InertiaErraticMotor()
        result = oscillate.oscillate_rotations(motor, rotations=3.0, cycles=3, speed_hz=5.0, poll_s=0.0)
        self.assertEqual(result["completed_cycles"], 3)
        self.assertEqual(motor.stopped, 1)
        self.assertEqual(motor.velocity_history, [5.0, -5.0, 5.0, -5.0, 5.0, -5.0])
        self.assertLessEqual(abs(result["final_turns"]), 0.3)

    def test_large_return_overshoot_between_cycles_does_not_abort_cycle_2(self):
        class HeavyOvershootMotor(FakeMotor):
            def __init__(self):
                super().__init__(counts_per_step_pos=0)
                self.actual_counts = 0
                self.vel_step = 0

            def get_position(self, unit="turns"):
                if self.running:
                    self.steps += 1
                    # Slow ramp reversal: causes >1.0 turn overshoot past 0 when reversing into cycle 2.
                    target = 6000 if self.velocity_target > 0 else -6000
                    if self.vel_step < target:
                        self.vel_step = min(target, self.vel_step + 600)
                    elif self.vel_step > target:
                        self.vel_step = max(target, self.vel_step - 600)
                    self.actual_counts += self.vel_step
                    self.counts = self.actual_counts % oscillate.COUNTS_PER_TURN
                return self.counts

        motor = HeavyOvershootMotor()
        result = oscillate.oscillate_rotations(motor, rotations=3.0, cycles=2, speed_hz=5.0, poll_s=0.0)
        self.assertEqual(result["completed_cycles"], 2)
        self.assertEqual(motor.stopped, 1)

    def test_fault_during_motion_aborts_immediately(self):
        motor = FakeMotor(counts_per_step_pos=8192, fault_on_step=4)
        with patch.object(oscillate.time, "sleep"):
            with self.assertRaisesRegex(RuntimeError, "0x1000"):
                oscillate.oscillate_rotations(motor, rotations=3.0, cycles=1, speed_hz=5.0, poll_s=0.01)
        self.assertEqual(motor.stopped, 1)

    def test_keyboard_interrupt_stops_motor_before_reraising(self):
        motor = FakeMotor(counts_per_step_pos=4096)
        with patch.object(oscillate.time, "sleep", side_effect=[None, None, KeyboardInterrupt]):
            with self.assertRaises(KeyboardInterrupt):
                oscillate.oscillate_rotations(motor, rotations=3.0, cycles=0, speed_hz=5.0, poll_s=0.01)
        self.assertEqual(motor.stopped, 1)

    def test_dwell_polls_and_zeros_velocity(self):
        motor = FakeMotor(counts_per_step_pos=8192)
        clock = itertools.count(0.0, 0.05)
        with patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)):
            oscillate.oscillate_rotations(
                motor, rotations=3.0, cycles=1, speed_hz=5.0, poll_s=0.01, dwell_s=0.1
            )
        self.assertEqual(motor.velocity_history, [5.0, 0.0, -5.0])

    def test_timeout_aborts_when_motor_stalls(self):
        motor = FakeMotor(counts_per_step_pos=0)
        clock = itertools.count(0.0, 1.0)
        with patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)):
            with self.assertRaisesRegex(RuntimeError, "did not reach turnaround"):
                oscillate.oscillate_rotations(
                    motor, rotations=3.0, cycles=1, speed_hz=5.0, poll_s=0.01, leg_timeout_s=2.0
                )

    def test_rejects_aliasing_speed_poll_combination(self):
        motor = FakeMotor(counts_per_step_pos=4096)
        with self.assertRaisesRegex(ValueError, "aliasing"):
            oscillate.oscillate_rotations(motor, rotations=3.0, cycles=1, speed_hz=30.0, poll_s=0.01)

    def test_rejects_non_finite_parameters(self):
        motor = FakeMotor(counts_per_step_pos=4096)
        for kwargs in (
            {"rotations": float("nan")},
            {"speed_hz": float("inf")},
            {"poll_s": float("nan")},
            {"dwell_s": float("nan")},
            {"leg_timeout_s": float("nan")},
        ):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                oscillate.oscillate_rotations(motor, **kwargs)

    def test_rejects_near_nyquist_single_poll_jump(self):
        motor = FakeMotor(counts_per_step_pos=15500)
        with patch.object(oscillate.time, "sleep"):
            with self.assertRaisesRegex(RuntimeError, "half-turn wrap limit"):
                oscillate.oscillate_rotations(motor, rotations=3.0, cycles=1, speed_hz=5.0, poll_s=0.01)

    def test_managed_ram_motor_stops_server_if_startup_fails(self):
        calls = []

        def fake_run(cmd, check=False):
            calls.append((cmd, check))
            if "-Stop" not in cmd:
                raise RuntimeError("startup timeout")
            return type("Completed", (), {"returncode": 1})()

        with tempfile.TemporaryDirectory() as tmpdir, \
                patch.object(oscillate, "check_pair"), \
                patch.object(ram.tempfile, "mkdtemp", return_value=str(Path(tmpdir) / "runtime")), \
                patch.object(ram.subprocess, "run", side_effect=fake_run), \
                self.assertRaisesRegex(RuntimeError, "startup timeout"):
            Path(tmpdir, "runtime").mkdir()
            with oscillate.managed_ram_motor(
                directory=oscillate.resolve_ram_directory(),
                port=4444,
                ccs_root="C:/ti/ccs1281/ccs",
                motor="M1",
                staged=False,
            ):
                pass
        self.assertEqual(len(calls), 2)
        self.assertIn("-Stop", calls[1][0])

    def test_managed_dss_server_cleans_runtime_dir_on_success(self):
        with patch.object(ram.subprocess, "run", return_value=type("Completed", (), {"returncode": 0})()):
            with ram.managed_dss_server(prefix="orca-test-", ccs_root="C:/ti/ccs1281/ccs", port=4444) as runtime:
                self.assertTrue(runtime.is_dir())
        self.assertFalse(runtime.exists())

    def test_aborts_immediately_if_motor_runs_opposite_locked_polarity(self):
        class ReversingMotor(FakeMotor):
            def get_position(self, unit="turns"):
                if self.running and self.steps >= 1:
                    self.counts = (self.counts - 4096) % oscillate.COUNTS_PER_TURN
                    self.steps += 1
                    return self.counts
                return super().get_position(unit)

        motor = ReversingMotor(counts_per_step_pos=2048)
        with patch.object(oscillate.time, "sleep"):
            with self.assertRaisesRegex(RuntimeError, "opposite the locked encoder polarity"):
                oscillate.oscillate_rotations(motor, rotations=3.0, cycles=1, speed_hz=5.0, poll_s=0.01)

    def test_dry_run_verifies_images_without_hardware(self):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            exit_code = oscillate.main(["--dry-run", "--moved-m2"])
        self.assertEqual(exit_code, 0)
        text = output.getvalue()
        self.assertIn("cpu1 RAM ranges and SHA-256 verified", text)
        payload = json.loads(text[text.index("{"):])
        self.assertEqual(payload["motor"], "M2")
        self.assertEqual(payload["target_counts"], 98304)
        self.assertTrue(payload["directory"].endswith("ti-ram-m2-moved"))

    def test_staged_cli_opens_ram_motor_with_selected_options(self):
        motor = FakeMotor(counts_per_step_pos=8192)
        session = Mock(return_value=contextlib.nullcontext(motor))
        with patch.object(oscillate, "open_ram_motor", session), \
                patch.object(oscillate.time, "sleep"), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            exit_code = oscillate.main(["--staged", "--motor", "m2", "--port", "4454", "--cycles", "1"])
        self.assertEqual(exit_code, 0)
        session.assert_called_once_with(
            directory=oscillate.resolve_ram_directory(moved_m2=False),
            port=4454,
            restore_settings=True,
            motor="M2",
        )
        self.assertIn('"completed_cycles": 1', output.getvalue())

    def test_cycle_delay_overrides_dwell_between_cycles(self):
        motor = FakeMotor(counts_per_step_pos=8192)
        clock = itertools.count(0.0, 0.05)
        with patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)):
            result = oscillate.oscillate_rotations(
                motor, rotations=3.0, cycles=2, speed_hz=5.0, poll_s=0.01, dwell_s=0.0, cycle_delay_s=0.1
            )
        self.assertEqual(result["completed_cycles"], 2)
        self.assertEqual(motor.velocity_history, [5.0, -5.0, 0.0, 5.0, -5.0])

    def test_timed_oscillation_runs_multiple_cycles_with_cycle_delay(self):
        motor = FakeMotor()
        clock = itertools.count(0.0, 0.25)
        with patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)):
            result = oscillate.oscillate_timed(
                motor, stroke_s=0.5, cycles=2, speed_hz=5.0, dwell_s=0.0, cycle_delay_s=0.5
            )
        self.assertEqual(result["mode"], "timed")
        self.assertEqual(result["completed_cycles"], 2)
        self.assertEqual(motor.started, 1)
        self.assertEqual(motor.stopped, 1)
        self.assertEqual(motor.velocity_history, [5.0, -5.0, 0.0, 5.0, -5.0])

    def test_timed_oscillation_aborts_on_fault(self):
        motor = FakeMotor()
        clock = itertools.count(0.0, 0.05)

        def check_with_fault(field):
            if field == "faultMtrNow" and clock_reads[0] >= 2:
                return 0x1000
            if field == "faultMtrNow":
                clock_reads[0] += 1
            return 0

        clock_reads = [0]
        motor.get = check_with_fault
        with patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)):
            with self.assertRaisesRegex(RuntimeError, "0x1000"):
                oscillate.oscillate_timed(motor, stroke_s=0.5, cycles=0, speed_hz=5.0, fault_poll_s=0.05)
        self.assertEqual(motor.stopped, 1)

    def test_staged_cli_timed_mode_with_stroke_s_and_cycle_delay(self):
        motor = FakeMotor()
        session = Mock(return_value=contextlib.nullcontext(motor))
        clock = itertools.count(0.0, 0.5)
        with patch.object(oscillate, "open_ram_motor", session), \
                patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            exit_code = oscillate.main([
                "--staged", "--stroke-s", "1.0", "--cycles", "2", "--speed", "5.0", "--cycle-delay-ms", "1000"
            ])
        self.assertEqual(exit_code, 0)
        self.assertIn('"mode": "timed"', output.getvalue())
        self.assertIn('"completed_cycles": 2', output.getvalue())
        self.assertEqual(motor.velocity_history, [5.0, -5.0, 0.0, 5.0, -5.0])


if __name__ == "__main__":
    unittest.main()
