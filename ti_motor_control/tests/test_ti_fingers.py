"""Test the Python two-finger command protocol without connecting a board."""

import unittest
from unittest.mock import patch

from ti_motor import fingers


class FingerTests(unittest.TestCase):
    def test_each_axis_opens_opposite_its_clockwise_sign(self):
        configured = {"M1": 1, "M2": -1}
        self.assertEqual(fingers.motion_command(["close", "both"], configured),
                         (9, configured))
        self.assertEqual(fingers.motion_command(["open", "both"], configured),
                         (6, {"M1": -1, "M2": 1}))
        self.assertEqual(fingers.motion_command(["open", "m1"], configured)[0], 2)
        self.assertEqual(fingers.motion_command(["close", "m2"], configured)[0], 8)

    def test_sign_is_required_only_for_selected_fingers(self):
        with self.assertRaisesRegex(ValueError, "M2"):
            fingers.motion_command(["close", "both"], {"M1": 1})
        self.assertEqual(fingers.motion_command(["jog", "m2", "-"], {}), (8, {"M2": -1}))

    def test_go_and_stop_write_only_the_shared_command_word(self):
        def reply(client, command, **args):
            if command == "resolveAddresses":
                offset = {"M1": 0x8C00, "M2": 0x8E00}[args["motor"]]
                fields = {name: {"address": offset + index * 2, "words": size}
                          for index, (name, size) in enumerate(fingers.STATUS_FIELDS.items())}
                return {"motor": args["motor"], "fields": fields}
            if command == "inspect":
                return {"halted": False}
            if command == "writeData":
                self.assertEqual(args["address"], 0x9000)
                self.assertEqual(args["typeSize"], 16)
                writes.append(args["value"])
                return {}
            if command == "readData":
                return {"value": 2 if args["address"] == 0x9001 and writes[-1] != fingers.STOP else
                        4 if args["address"] == 0x9001 else 0}
            self.fail(f"Unexpected debugger command {command}")

        writes = []
        with patch.object(fingers, "_command", side_effect=reply):
            motors = fingers.FingerController(object(), (0x9000, 0x9001), {"M1": -1, "M2": 1})
            self.assertEqual(motors.move("open")["result"], "timed stop")
            self.assertEqual(motors.stop(), "stopped")
            self.assertEqual(writes, [9, fingers.STOP])


if __name__ == "__main__":
    unittest.main()
