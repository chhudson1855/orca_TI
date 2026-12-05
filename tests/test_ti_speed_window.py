from contextlib import nullcontext
import io
from pathlib import Path
import struct
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts/superomegatests/ram_test"
with patch.object(sys, "path", [str(SCRIPTS), *sys.path]):
    import speed_window as capture


def samples(count, *, before=139, step=150):
    rows = []
    for i in range(count):
        encoder = 1000 if i <= before else (1000 - step * (i - before)) % 32768
        rows.append(capture.SAMPLE.pack(120 + i * 200_000, 10_000 + i * 16,
                                        min(i * 0.02, 3.0), 2.5, -0.003, -0.002,
                                        encoder, 250, 0x19, 1, 0, 0, 0, 6))
    return b"".join(rows)


class SpeedWindowTests(unittest.TestCase):
    def test_count_delta_wrap_both_directions(self):
        self.assertEqual(capture.wrapped_delta(32760, 8), 16)
        self.assertEqual(capture.wrapped_delta(8, 32760), -16)
        self.assertEqual(capture.wrapped_delta(0, 16384), 16384)

    def test_exact_cutoff_retains_both_endpoints_across_wrap(self):
        result = capture.decode_result(samples(160), 200_000_000, 7, 139, -3000)
        trigger = result["trigger"]
        self.assertEqual(result["stop_reason"], "encoder_count_limit")
        self.assertEqual(trigger["before"], result["samples"][139])
        self.assertEqual(trigger["after"], result["samples"][159])
        self.assertEqual(trigger["after"]["encoder_count"], 30768)
        self.assertEqual(trigger["after"]["peer_count"], 250)
        self.assertTrue(trigger["after"]["encoder_flags"]["speed_loop_enabled"])
        self.assertAlmostEqual(trigger["after"]["demand_a"], -0.003)
        self.assertAlmostEqual(trigger["window_ms"], 20.0)
        self.assertAlmostEqual(trigger["shaft_rpm"], 274.658203125)
        self.assertAlmostEqual(trigger["mean_estimated_hz"], 2.5)

    def test_first_guard_uses_actual_shorter_window(self):
        result = capture.decode_result(samples(20, before=0, step=160), 200_000_000, 7, 0, -3040)
        self.assertEqual(result["trigger"]["window_ms"], 19.0)

    def test_rejects_bad_delta_or_guard_phase(self):
        for before, delta in [(138, -3000), (139, -2949)]:
            with self.subTest(before=before, delta=delta), self.assertRaises(ValueError):
                capture.decode_result(samples(160), 200_000_000, 7, before, delta)

    def test_non_count_stops_do_not_claim_a_trigger(self):
        self.assertIsNone(capture.decode_result(samples(301), 200_000_000, 2, 0xFFFF, 0)["trigger"])
        self.assertEqual(capture.decode_result(b"", 200_000_000, 3, 0xFFFF, 0)["samples"], [])

    def test_download_uses_word_addresses_and_signed_dss_values(self):
        addresses = dict(zip(capture.SYMBOLS, range(0x8000, 0x8010, 2)))
        addresses["benchTrace"] = 0x10004
        data = samples(160)
        words = dict(zip((addresses[n] for n in ("benchState", "benchSamples", "benchDelta",
                                                "benchClockHz", "benchBefore")),
                         (7, 160, -3000, 200_000_000, 139)))
        reads = []

        def execute(command):
            address, count = command["address"], command["numValues"]
            if command["name"] == "readData":
                return {"status": "OK", "value": words[address]}
            self.assertEqual(command["name"], "readDataArray")
            self.assertEqual(command["typeSize"], 32)
            reads.append((address, count))
            offset = (address - addresses["benchTrace"]) * 2
            values = struct.unpack_from(f"<{count}i", data, offset)
            return {"status": "OK", "value": ",".join(map(str, values))}

        result = capture.download(SimpleNamespace(_client=SimpleNamespace(execute=execute)), addresses)
        self.assertEqual(reads[1], (0x10004 + 16 * 20, 160))
        self.assertEqual(result["trigger"]["wrapped_delta_counts"], -3000)

    def test_operator_decline_does_not_open_powered_session(self):
        destination = Mock(spec=Path)
        destination.exists.return_value = False
        destination.parent.is_dir.return_value = True
        with (patch.object(capture, "check_pair", return_value={"cpu1": (None, b"image")}),
              patch.object(capture, "capture_symbols"),
              patch.object(capture, "open_ram_motor") as open_motor,
              patch("builtins.input", return_value="no")):
            with self.assertRaisesRegex(RuntimeError, "cancelled"):
                capture.run_capture(Path("unused"), 4444, destination)
        open_motor.assert_not_called()

    def test_operator_cues_precede_arming_and_cleanup_precedes_download(self):
        events = []
        status = {"flagRunIdentAndOnLine": 0, "flagEnableRunAndIdentify": 0}
        motor = SimpleNamespace(_client=None, stop=lambda: events.append("stop"), get_status=lambda: status)
        destination = Mock(spec=Path)
        destination.exists.return_value = False
        destination.parent.is_dir.return_value = True
        output = io.StringIO()
        destination.open.return_value = nullcontext(output)
        with (patch.object(capture, "check_pair", return_value={"cpu1": (None, b"image")}),
              patch.object(capture, "capture_symbols", return_value={"benchCommand": 0x8000}),
              patch.object(capture, "open_ram_motor", return_value=nullcontext(motor)),
              patch.object(capture, "verify_idle", side_effect=lambda *a: events.append("idle")),
              patch.object(capture, "_command", side_effect=lambda *a, **kw: events.append(kw["value"])),
              patch.object(capture, "download", side_effect=lambda *a: events.append("download") or
                           {"stop_reason": "timed_stop"}),
              patch.object(capture.time, "sleep", side_effect=lambda seconds: events.append(seconds)),
              patch("builtins.input", return_value="READY"),
              patch("builtins.print", side_effect=lambda message, **kw: events.append(message.split()[0]))):
            capture.run_capture(Path("unused"), 4444, destination)
        self.assertEqual(events, ["idle", "15-second", 10, "5-second", 5, "idle",
                                  1, 0.5, 0, "stop", "download", "M1"])
        destination.open.assert_called_once_with("x")
        self.assertIn('"stop_reason": "timed_stop"', output.getvalue())
