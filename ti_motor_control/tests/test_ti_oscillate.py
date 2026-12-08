"""Test the host-side back-and-forth rotation controller offline."""

import contextlib
import importlib
import io
import itertools
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

from ti_motor import _broker, oscillate, ram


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
                patch.object(ram, "check_pair", return_value={"cpu1": (Path("cpu1.out"), b""), "cpu2": (Path("cpu2.out"), b"")}), \
                patch.object(ram, "persistent_runtime_directory", return_value=Path(tmpdir) / "runtime"), \
                patch.object(ram, "DSSClient", side_effect=ConnectionRefusedError("closed")), \
                patch.object(ram.subprocess, "run", side_effect=fake_run), \
                self.assertRaisesRegex(RuntimeError, "startup timeout"):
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

    def test_open_or_boot_warm_resumes_without_restaging_or_stopping_server(self):
        cpu1_reads = iter([100, 150, 0, 0, 0, 24.0, 0.3, 1, 0])
        cpu2_states = iter([
            {"status": "OK", "initialized": 1, "isr": 10},
            {"status": "OK", "initialized": 1, "isr": 10},
            {"status": "OK", "initialized": 1, "isr": 20},
        ])

        class FakeClient:
            def __init__(self, core):
                self.core = core
                self.commands = []

            def open(self):
                pass

            def close(self):
                pass

            def execute(self, cmd):
                self.commands.append(cmd["name"])
                name = cmd["name"]
                if name == "connect":
                    return {"status": "FAIL", "message": "Target is already connected"}
                if name == "inspect":
                    return {"status": "OK", "connected": True, "halted": True, "pc": 0xA100}
                if name == "verifyProgram":
                    return {"status": "OK"}
                if name == "ramStartupState" and self.core == "cpu2":
                    return next(cpu2_states)
                return {"status": "OK"}

        cpu1_client = FakeClient("cpu1")
        cpu2_client = FakeClient("cpu2")
        fake_ctrl = Mock()
        fake_ctrl.motor = "M1"
        fake_ctrl.get.side_effect = lambda key: 1 if key == "flagInitializeDone" else next(cpu1_reads)
        fake_ctrl._session.return_value = contextlib.nullcontext(fake_ctrl)

        with tempfile.TemporaryDirectory() as tmpdir, \
                patch.object(ram, "check_pair", return_value={"cpu1": (Path("cpu1.out"), b""), "cpu2": (Path("cpu2.out"), b"")}), \
                patch.object(ram, "persistent_runtime_directory", return_value=Path(tmpdir)), \
                patch.object(ram, "read_broker_info", return_value=None), \
                patch.object(ram, "DSSClient", side_effect=[cpu1_client, cpu2_client]), \
                patch.object(ram, "MotorController", return_value=fake_ctrl), \
                patch.object(ram, "stage") as stage_mock, \
                patch.object(ram.subprocess, "run") as run_mock, \
                patch.object(ram.time, "sleep"):
            ram._record_active_directory(tmpdir, Path(tmpdir) / "ram-dir")
            with ram.open_or_boot_ram_motor(directory=Path(tmpdir) / "ram-dir", port=4444, keep_server=False) as ctrl:
                self.assertIs(ctrl, fake_ctrl)
        stage_mock.assert_not_called()
        run_mock.assert_not_called()
        self.assertIn("runAsynch", cpu1_client.commands)
        self.assertIn("runAsynch", cpu2_client.commands)

    def test_keep_server_survives_keyboard_interrupt_after_boot(self):
        fake_ctrl = Mock()
        fake_ctrl._session.return_value = contextlib.nullcontext(fake_ctrl)

        with tempfile.TemporaryDirectory() as tmpdir, \
                patch.object(ram, "check_pair", return_value={"cpu1": (Path("cpu1.out"), b""), "cpu2": (Path("cpu2.out"), b"")}), \
                patch.object(ram, "persistent_runtime_directory", return_value=Path(tmpdir) / "runtime"), \
                patch.object(ram, "read_broker_info", return_value=None), \
                patch.object(ram, "DSSClient", side_effect=ConnectionRefusedError("closed")), \
                patch.object(ram, "_connect_halted", side_effect=[Mock(), Mock()]), \
                patch.object(ram, "stage"), \
                patch.object(ram, "_initialize", return_value=fake_ctrl), \
                patch.object(ram, "start_dss_server") as start_mock, \
                patch.object(ram, "start_broker", return_value={"cpu1_port": 5001, "cpu2_port": 5002}) as broker_mock, \
                patch.object(ram, "stop_dss_server") as stop_mock:
            Path(tmpdir, "runtime").mkdir()
            with self.assertRaises(KeyboardInterrupt):
                with ram.open_or_boot_ram_motor(port=4444, keep_server=True):
                    raise KeyboardInterrupt()
        start_mock.assert_called_once()
        broker_mock.assert_called_once()
        stop_mock.assert_not_called()

    def test_open_or_boot_reattaches_through_broker_without_halting_or_verify(self):
        cpu1_reads = iter([100, 150, 0, 0, 0, 24.0, 0.3, 1, 0])
        cpu2_states = iter([
            {"status": "OK", "initialized": 1, "isr": 10},
            {"status": "OK", "initialized": 1, "isr": 10},
            {"status": "OK", "initialized": 1, "isr": 20},
        ])

        class FakeClient:
            def __init__(self, core):
                self.core = core
                self.commands = []

            def open(self):
                pass

            def close(self):
                pass

            def execute(self, cmd):
                self.commands.append(cmd["name"])
                name = cmd["name"]
                if name == "connect":
                    return {"status": "OK"}
                if name == "inspect":
                    return {"status": "OK", "connected": True, "halted": False, "pc": 0xA100}
                if name == "ramStartupState" and self.core == "cpu2":
                    return next(cpu2_states)
                return {"status": "OK"}

        cpu1_client = FakeClient("cpu1")
        cpu2_client = FakeClient("cpu2")
        fake_ctrl = Mock()
        fake_ctrl.motor = "M1"
        fake_ctrl.get.side_effect = lambda key: 1 if key == "flagInitializeDone" else next(cpu1_reads)
        fake_ctrl._session.return_value = contextlib.nullcontext(fake_ctrl)

        with tempfile.TemporaryDirectory() as tmpdir, \
                patch.object(ram, "check_pair", return_value={"cpu1": (Path("cpu1.out"), b""), "cpu2": (Path("cpu2.out"), b"")}), \
                patch.object(ram, "persistent_runtime_directory", return_value=Path(tmpdir)), \
                patch.object(ram, "read_broker_info", return_value={"cpu1_port": 5001, "cpu2_port": 5002}), \
                patch.object(ram, "DSSClient", side_effect=[cpu1_client, cpu2_client]), \
                patch.object(ram, "MotorController", return_value=fake_ctrl) as ctrl_cls, \
                patch.object(ram, "stage") as stage_mock, \
                patch.object(ram.time, "sleep"):
            ram._record_active_directory(tmpdir, Path(tmpdir) / "ram-dir")
            with ram.open_or_boot_ram_motor(directory=Path(tmpdir) / "ram-dir", port=4444) as ctrl:
                self.assertIs(ctrl, fake_ctrl)
        ctrl_cls.assert_called_once_with(cpu1_client, Path("cpu1.out"), motor="M1", verify=False)
        self.assertNotIn("verifyProgram", cpu2_client.commands)
        self.assertNotIn("runAsynch", cpu1_client.commands)
        stage_mock.assert_not_called()

    def test_broker_keeps_upstream_dss_sockets_open_across_client_disconnects(self):
        upstream = Mock()
        upstream.execute.side_effect = [
            {"status": "OK"},
            {"status": "OK", "value": 42},
            {"status": "OK", "value": 99},
        ]
        with patch.object(_broker, "DSSClient", return_value=upstream):
            bridge = _broker._CoreBridge(4444)
        upstream.open.assert_called_once()

        self.assertEqual(bridge.execute({"name": "connect"}), {"status": "OK"})
        self.assertEqual(bridge.execute({"name": "readData"}), {"status": "OK", "value": 42})
        # Second client connect does not re-open or re-send connect to upstream TestServer.
        self.assertEqual(bridge.execute({"name": "connect"}), {"status": "OK"})
        self.assertEqual(bridge.execute({"name": "readData"}), {"status": "OK", "value": 99})
        self.assertEqual(upstream.execute.call_count, 3)
        upstream.close.assert_not_called()

        shutdown_mock = Mock()
        handler = object.__new__(_broker._ProxyHandler)
        handler.rfile = io.BytesIO(b'{"name": "connect"}\n{"name": "__shutdown__"}\n')
        handler.wfile = io.BytesIO()
        handler.server = Mock(bridge=bridge, on_shutdown=shutdown_mock)
        handler.handle()
        replies = [json.loads(line) for line in handler.wfile.getvalue().decode().splitlines()]
        self.assertEqual(replies, [{"status": "OK"}, {"status": "OK"}])
        shutdown_mock.assert_called_once()
        bridge.close()
        upstream.close.assert_called_once()

    def test_stop_server_cli_stops_persistent_server(self):
        with patch.object(oscillate, "stop_dss_server") as stop_mock:
            exit_code = oscillate.main(["--stop-server", "--port", "4454"])
        self.assertEqual(exit_code, 0)
        stop_mock.assert_called_once_with(port=4454)

    def test_clear_recoverable_faults_clears_feedback_lost_when_spi_ok(self):
        ctrl = Mock()
        ctrl.motor = "M1"
        state = {"now": 0x1000, "use": 0x1000}

        def get_field(name):
            return state["now"] if name == "faultMtrNow" else state["use"]

        def set_field(name, val):
            if name == "flagClearFaults" and val == 1:
                state["now"] = 0
                state["use"] = 0

        ctrl.get.side_effect = get_field
        ctrl.set.side_effect = set_field
        ctrl.get_encoder_status.return_value = {"spi_framing_fault": 0, "feedback_lost_while_running": 1}

        ram._clear_recoverable_faults(ctrl)
        ctrl.set.assert_called_once_with("flagClearFaults", 1)

        ctrl.get_encoder_status.return_value = {"spi_framing_fault": 1, "feedback_lost_while_running": 1}
        state["now"] = 0x1000
        with self.assertRaisesRegex(RuntimeError, "spi_framing_fault=1"):
            ram._clear_recoverable_faults(ctrl)

    def test_cli_waits_for_restart_delay_before_starting(self):
        motor = FakeMotor()
        wait_ticks = iter([100, 0])

        def fake_get(field):
            if field == "stopWaitTimeCnt":
                return next(wait_ticks)
            return 0

        motor.get = fake_get
        session = Mock(return_value=contextlib.nullcontext(motor))
        clock = itertools.count(0.0, 0.5)
        with patch.object(oscillate, "open_or_boot_ram_motor", session), \
                patch("ti_motor.controller.time.sleep"), \
                patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            exit_code = oscillate.main(["--stroke-s", "0.5", "--cycles", "1"])
        self.assertEqual(exit_code, 0)
        self.assertIn("Waiting", output.getvalue())
        self.assertIn('"completed_cycles": 1', output.getvalue())

    def test_cli_reports_crc_errors_delta_in_summary(self):
        motor = FakeMotor()
        motor.get_encoder_status = Mock(side_effect=[{"crc_errors": 10}, {"crc_errors": 14}])
        session = Mock(return_value=contextlib.nullcontext(motor))
        clock = itertools.count(0.0, 0.5)
        with patch.object(oscillate, "open_or_boot_ram_motor", session), \
                patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            exit_code = oscillate.main(["--stroke-s", "0.5", "--cycles", "1"])
        self.assertEqual(exit_code, 0)
        self.assertIn('"crc_errors_delta": 4', output.getvalue())

    def test_dual_motor_timed_oscillation_with_m2_invert(self):
        m1 = FakeMotor()
        m2 = FakeMotor()
        m2.motor = "M2"
        clock = itertools.count(0.0, 0.25)
        with patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)):
            result = oscillate.oscillate_timed(
                [m1, m2],
                stroke_s=0.5,
                cycles=2,
                speed_hz=5.0,
                dwell_s=0.0,
                cycle_delay_s=0.5,
                direction_signs={"M2": -1.0},
            )
        self.assertEqual(result["motors"], ["M1", "M2"])
        self.assertEqual(result["completed_cycles"], 2)
        self.assertEqual(m1.started, 1)
        self.assertEqual(m2.started, 1)
        self.assertEqual(m1.stopped, 1)
        self.assertEqual(m2.stopped, 1)
        self.assertEqual(m1.velocity_history, [5.0, -5.0, 0.0, 5.0, -5.0])
        self.assertEqual(m2.velocity_history, [-5.0, 5.0, -0.0, -5.0, 5.0])

    def test_dual_motor_fault_on_m2_stops_both_motors(self):
        m1 = FakeMotor()
        m2 = FakeMotor()
        m2.motor = "M2"
        clock = itertools.count(0.0, 0.05)
        checks = [0]

        def m2_get(field):
            if field == "faultMtrNow":
                checks[0] += 1
                if checks[0] >= 2:
                    return 0x1000
            return 0

        m2.get = m2_get
        with patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)):
            with self.assertRaisesRegex(RuntimeError, "M2 fault during motion: 0x1000"):
                oscillate.oscillate_timed([m1, m2], stroke_s=0.5, cycles=0, speed_hz=5.0, fault_poll_s=0.05)
        self.assertEqual(m1.stopped, 1)
        self.assertEqual(m2.stopped, 1)

    def test_timed_midstroke_poll_reads_only_faultMtrNow(self):
        motor = FakeMotor()
        reads = []
        orig_get = motor.get

        def tracking_get(field):
            reads.append(field)
            return orig_get(field)

        motor.get = tracking_get
        clock = itertools.count(0.0, 0.25)
        with patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)):
            oscillate.oscillate_timed(motor, stroke_s=0.5, cycles=1, speed_hz=5.0, fault_poll_s=0.25)
        # 2 full checks at start/turnaround (Now+Use) + 2 midstroke checks (Now only) = 4 Now, 2 Use
        self.assertEqual(reads.count("faultMtrNow"), 4)
        self.assertEqual(reads.count("faultMtrUse"), 2)

    def test_dual_motor_cli_validation_and_dry_run(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            oscillate.main(["--motor", "both"])
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            oscillate.main(["--moved-m2", "--motor", "both", "--stroke-s", "0.5"])
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            oscillate.main(["--motor", "M1", "--m2-invert", "--stroke-s", "0.5"])

        with contextlib.redirect_stdout(io.StringIO()) as output:
            exit_code = oscillate.main(["--dry-run", "--motor", "both", "--m2-invert", "--stroke-s", "0.7"])
        self.assertEqual(exit_code, 0)
        text = output.getvalue()
        payload = json.loads(text[text.index("{"):])
        self.assertEqual(payload["motors"], ["M1", "M2"])
        self.assertTrue(payload["m2_invert"])
        self.assertEqual(payload["stroke_s"], 0.7)

    def test_open_or_boot_ram_motors_through_broker_shares_cpu1_and_restores_both(self):
        cpu1_reads = iter([100, 150, 0, 0, 0, 24.0, 0.3, 0, 0, 0, 24.0, 0.3, 1, 1, 0])
        cpu2_states = iter([
            {"status": "OK", "initialized": 1, "isr": 10},
            {"status": "OK", "initialized": 1, "isr": 10},
            {"status": "OK", "initialized": 1, "isr": 20},
        ])

        class FakeClient:
            def __init__(self, core):
                self.core = core

            def open(self):
                pass

            def close(self):
                pass

            def execute(self, cmd):
                if cmd["name"] == "connect":
                    return {"status": "OK"}
                if cmd["name"] == "inspect":
                    return {"status": "OK", "connected": True, "halted": False, "pc": 0xA100}
                if cmd["name"] == "ramStartupState" and self.core == "cpu2":
                    return next(cpu2_states)
                return {"status": "OK"}

        m1_ctrl = Mock(motor="M1")
        m2_ctrl = Mock(motor="M2")
        m1_ctrl.get.side_effect = lambda key: 1 if key == "flagInitializeDone" else next(cpu1_reads)
        m2_ctrl.get.side_effect = lambda key: 1 if key == "flagInitializeDone" else next(cpu1_reads)
        m1_ctrl._session.return_value = contextlib.nullcontext(m1_ctrl)
        m2_ctrl._session.return_value = contextlib.nullcontext(m2_ctrl)

        with tempfile.TemporaryDirectory() as tmpdir, \
                patch.object(ram, "check_pair", return_value={"cpu1": (Path("cpu1.out"), b""), "cpu2": (Path("cpu2.out"), b"")}), \
                patch.object(ram, "persistent_runtime_directory", return_value=Path(tmpdir)), \
                patch.object(ram, "read_broker_info", return_value={"cpu1_port": 5001, "cpu2_port": 5002}), \
                patch.object(ram, "DSSClient", side_effect=[FakeClient("cpu1"), FakeClient("cpu2")]), \
                patch.object(ram, "MotorController", side_effect=[m1_ctrl, m2_ctrl]) as ctrl_cls, \
                patch.object(ram.time, "sleep"):
            ram._record_active_directory(tmpdir, Path(tmpdir) / "ram-dir")
            with ram.open_or_boot_ram_motors(
                directory=Path(tmpdir) / "ram-dir",
                port=4444,
                motors=("M1", "M2"),
            ) as ctrls:
                self.assertEqual(ctrls, [m1_ctrl, m2_ctrl])
        self.assertEqual(ctrl_cls.call_count, 2)
        m1_ctrl._session.assert_called_once_with(restore_settings=False)
        m2_ctrl._session.assert_called_once_with(restore_settings=False)

    def test_disconnected_target_reports_recovery_instructions_instead_of_halt_error(self):
        class DisconnectedClient:
            def __init__(self):
                self.connect_calls = 0

            def open(self):
                pass

            def close(self):
                pass

            def execute(self, cmd):
                if cmd["name"] == "inspect":
                    return {"status": "OK", "connected": False, "halted": None, "pc": None}
                if cmd["name"] == "connect":
                    self.connect_calls += 1
                    if self.connect_calls == 1 and not cmd.get("force"):
                        return {"status": "OK"}
                    return {"status": "FAIL", "message": "Error -1135"}
                return {"status": "OK"}

        with tempfile.TemporaryDirectory() as tmpdir, \
                patch.object(ram, "check_pair", return_value={"cpu1": (Path("cpu1.out"), b""), "cpu2": (Path("cpu2.out"), b"")}), \
                patch.object(ram, "persistent_runtime_directory", return_value=Path(tmpdir)), \
                patch.object(ram, "read_broker_info", return_value={"cpu1_port": 5001, "cpu2_port": 5002}), \
                patch.object(ram, "DSSClient", side_effect=[DisconnectedClient(), DisconnectedClient()]):
            with self.assertRaisesRegex(RuntimeError, "--stop-server"):
                with ram.open_or_boot_ram_motor(port=4444):
                    pass

    def test_broker_clears_connected_cache_on_0x200000_and_forwards_force_connect(self):
        upstream = Mock()
        upstream.execute.side_effect = [
            {"status": "OK"},
            {"status": "FAIL", "message": "Error: 0x200000"},
            {"status": "FAIL", "message": "Error -1044"},
        ]
        with patch.object(_broker, "DSSClient", return_value=upstream):
            bridge = _broker._CoreBridge(4444)
        self.assertEqual(bridge.execute({"name": "connect"}), {"status": "OK"})
        self.assertTrue(bridge.connected)
        self.assertEqual(bridge.execute({"name": "readData"})["status"], "FAIL")
        self.assertFalse(bridge.connected)
        self.assertEqual(bridge.execute({"name": "connect", "force": True})["status"], "FAIL")
        self.assertEqual(upstream.execute.call_args_list[-1].args[0], {"name": "connect"})

    def test_open_or_boot_restages_when_server_alive_but_target_reset(self):
        class FakeClient:
            def open(self):
                pass

            def close(self):
                pass

            def execute(self, cmd):
                if cmd["name"] == "connect":
                    return {"status": "FAIL", "message": "Target is already connected"}
                if cmd["name"] == "inspect":
                    return {"status": "OK", "connected": True, "halted": False, "pc": 0x0}
                if cmd["name"] == "verifyProgram":
                    return {"status": "FAIL", "message": "program differs"}
                return {"status": "OK"}

        fake_ctrl = Mock()
        fake_ctrl._session.return_value = contextlib.nullcontext(fake_ctrl)

        with tempfile.TemporaryDirectory() as tmpdir, \
                patch.object(ram, "check_pair", return_value={"cpu1": (Path("cpu1.out"), b""), "cpu2": (Path("cpu2.out"), b"")}), \
                patch.object(ram, "persistent_runtime_directory", return_value=Path(tmpdir)), \
                patch.object(ram, "read_broker_info", return_value=None), \
                patch.object(ram, "DSSClient", side_effect=[FakeClient(), FakeClient()]), \
                patch.object(ram, "stage") as stage_mock, \
                patch.object(ram, "_initialize", side_effect=[RuntimeError("not staged"), fake_ctrl]) as init_mock, \
                patch.object(ram.subprocess, "run") as run_mock:
            ram._record_active_directory(tmpdir, Path(tmpdir) / "ram-dir")
            with ram.open_or_boot_ram_motor(directory=Path(tmpdir) / "ram-dir", port=4444) as ctrl:
                self.assertIs(ctrl, fake_ctrl)
        stage_mock.assert_called_once()
        self.assertEqual(init_mock.call_count, 2)
        run_mock.assert_not_called()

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

    def test_encoder_fault_0x1000_includes_diagnostic_status(self):
        motor = FakeMotor(counts_per_step_pos=8192, fault_on_step=4)
        motor.get_encoder_status = Mock(return_value={
            "has_valid_sample": 1,
            "spi_framing_fault": 1,
            "feedback_lost_while_running": 0,
            "consecutive_rejected_frames": 1,
            "crc_errors": 3,
        })
        with patch.object(oscillate.time, "sleep"):
            with self.assertRaisesRegex(RuntimeError, r"0x1000.*spi_framing_fault=1.*crc_errors=3"):
                oscillate.oscillate_rotations(motor, rotations=3.0, cycles=1, speed_hz=5.0, poll_s=0.01)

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

    def test_dual_motor_timed_oscillation_with_per_motor_speeds(self):
        m1 = FakeMotor()
        m2 = FakeMotor()
        m2.motor = "M2"
        clock = itertools.count(0.0, 0.25)
        with patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)):
            result = oscillate.oscillate_timed(
                [m1, m2],
                stroke_s=0.5,
                cycles=2,
                speed_hz=5.0,
                dwell_s=0.0,
                cycle_delay_s=0.5,
                direction_signs={"M2": -1.0},
                speed_hz_by_motor={"M1": 10.0, "M2": 5.0},
            )
        self.assertEqual(result["motors"], ["M1", "M2"])
        self.assertEqual(result["speed_hz_by_motor"], {"M1": 10.0, "M2": 5.0})
        self.assertEqual(m1.velocity_history, [10.0, -10.0, 0.0, 10.0, -10.0])
        self.assertEqual(m2.velocity_history, [-5.0, 5.0, 0.0, -5.0, 5.0])

    def test_mj_profile_and_gear_ratio_cli_and_staged_execution(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            oscillate.main(["--mj", "--moved-m2", "--stroke-s", "0.5"])
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            oscillate.main(["--motor", "M1", "--m2-speed", "5.0"])
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            oscillate.main(["--motor", "both", "--m1-gear-ratio", "30", "--stroke-s", "0.5"])
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            oscillate.main(["--m1-gear-ratio", "0"])

        self.assertEqual(
            oscillate.resolve_motor_speeds(("M1", "M2"), 5.0, gear_ratios={"M1": 30.0, "M2": 15.0}),
            {"M1": 10.0, "M2": 5.0},
        )
        self.assertEqual(
            oscillate.resolve_motor_speeds(("M1", "M2"), 5.0, m1_speed=7.5, gear_ratios={"M1": 30.0, "M2": 15.0}),
            {"M1": 7.5, "M2": 5.0},
        )

        with contextlib.redirect_stdout(io.StringIO()) as output:
            exit_code = oscillate.main([
                "--dry-run", "--mj", "--motor", "both", "--m2-invert", "--stroke-s", "0.7", "--speed", "5.0"
            ])
        self.assertEqual(exit_code, 0)
        text = output.getvalue()
        payload = json.loads(text[text.index("{"):])
        self.assertTrue(payload["directory"].endswith("ti-ram-mj"))
        self.assertTrue(payload["mj"])
        self.assertEqual(payload["speed_hz_by_motor"], {"M1": 10.0, "M2": 5.0})
        self.assertEqual(payload["gear_ratios"], {"M1": 30.0, "M2": 15.0})

        m1 = FakeMotor()
        m2 = FakeMotor()
        m2.motor = "M2"
        session = Mock(return_value=contextlib.nullcontext([m1, m2]))
        clock = itertools.count(0.0, 0.5)
        with patch.object(oscillate, "open_ram_motors", session), \
                patch.object(oscillate.time, "sleep"), \
                patch.object(oscillate.time, "monotonic", side_effect=lambda: next(clock)), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            exit_code = oscillate.main([
                "--staged", "--mj", "--motor", "both", "--m2-invert", "--stroke-s", "0.5", "--speed", "5.0", "--cycles", "1"
            ])
        self.assertEqual(exit_code, 0)
        self.assertEqual(m1.velocity_history, [10.0, -10.0])
        self.assertEqual(m2.velocity_history, [-5.0, 5.0])
        out = output.getvalue()
        summary = json.loads(out[out.index("\n{\n") + 1:])
        self.assertEqual(summary["speed_hz_by_motor"], {"M1": 10.0, "M2": 5.0})
        self.assertEqual(summary["gear_ratios"], {"M1": 30.0, "M2": 15.0})

    def test_build_ram_prepare_encoder_inits_patches_only_hand_id_4(self):
        firmware_dir = str((Path(__file__).resolve().parents[1] / "firmware").resolve())
        with patch.object(sys, "path", [firmware_dir, *sys.path]):
            build_ram = importlib.import_module("build_ram")
        self.assertTrue(build_ram.SOURCE.is_file())
        sample = """#define HAND_ID     4
#if (HAND_ID == 1)
#define HAND_M1_ENC_INIT        (6860.0f)
#define HAND_M2_ENC_INIT        (19305.0f)
#elif (HAND_ID == 4)
#define HAND_M1_ENC_INIT        (71.0f)
#define HAND_M2_ENC_INIT        (8060.0f)
#define HAND_M3_ENC_INIT        (187.0f)
#endif
"""
        with tempfile.TemporaryDirectory() as tmpdir:
            root = Path(tmpdir)
            header = root / "src_motor/hand_motor_cal.h"
            header.parent.mkdir(parents=True)
            header.write_text(sample)
            build_ram.prepare_encoder_inits(root, m1_enc_init=16, m2_enc_init=62)
            updated = header.read_text()
        self.assertIn("#define HAND_M1_ENC_INIT        (6860.0f)", updated)
        self.assertIn("#define HAND_M2_ENC_INIT        (19305.0f)", updated)
        self.assertIn("#define HAND_M1_ENC_INIT        (16.0f)", updated)
        self.assertIn("#define HAND_M2_ENC_INIT        (62.0f)", updated)
        self.assertIn("#define HAND_M3_ENC_INIT        (187.0f)", updated)


if __name__ == "__main__":
    unittest.main()
