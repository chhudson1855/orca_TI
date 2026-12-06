"""Open, close, or jog the two fingers on a dedicated TI RAM image."""

import argparse
from contextlib import ExitStack, contextmanager
import json
from pathlib import Path
import struct
import subprocess
import tempfile
import time

from ._ram_images import check_pair
from .controller import MONITOR_TICK_SECONDS, SUPPORTED_MOTORS, _command
from .ram import _connect_halted, _initialize, stage

ROOT = Path(__file__).resolve().parents[1]
STOP = 16
STATES = ("idle", "running", "timed stop", "start refused",
          "stopped", "interrupted", "travel limit")
STATUS_FIELDS = {"flagRunIdentAndOnLine": 1, "flagEnableRunAndIdentify": 1,
                 "faultMtrNow.all": 1, "stopWaitTimeCnt": 1, "encNow": 2}
HELP = "open M1|M2|both, close M1|M2|both, jog M1|M2 +|-, status, stop, quit"


def motion_command(words, close_signs):
    """Encode a signed jog for each selected motor into one firmware command."""
    if len(words) not in (2, 3):
        raise ValueError(HELP)
    action, target, *direction = (word.lower() for word in words)
    target = target.upper()
    if action == "jog" and target in SUPPORTED_MOTORS and direction in (["+"], ["-"]):
        signs = {target: 1 if direction == ["+"] else -1}
    elif action in ("open", "close") and not direction and target in (*SUPPORTED_MOTORS, "BOTH"):
        names = SUPPORTED_MOTORS if target == "BOTH" else (target,)
        signs = {}
        for name in names:
            sign = close_signs.get(name)
            if sign not in (-1, 1):
                raise ValueError(f"Confirm the clockwise sign for {name} before using open or close.")
            signs[name] = sign if action == "close" else -sign
    else:
        raise ValueError(HELP)
    command = sum((1 if signs[name] > 0 else 2) << (2 * index)
                  for index, name in enumerate(SUPPORTED_MOTORS) if name in signs)
    return command, signs


def finger_symbols(data):
    """Find the two 16-bit mailbox words in the already verified CPU1 ELF."""
    header = struct.unpack_from("<16sHHIIIIIHHHHHH", data)
    sections = [struct.unpack_from("<10I", data, header[6] + i * header[11])
                for i in range(header[12])]
    symtab, = (section for section in sections if section[1] == 2)
    names = sections[symtab[6]]
    strings = data[names[4]:names[4] + names[5]]
    expected = {b"fingerCommand", b"fingerState"}
    found = {}
    for symbol in struct.iter_unpack("<IIIBBH", data[symtab[4]:symtab[4] + symtab[5]]):
        start, address, size, info, _, section = symbol
        name = strings[start:].split(b"\0", 1)[0]
        if name in expected:
            if (name in found or info & 15 != 1 or size != 2 or
                    not 0 < section < len(sections) or not 0x8000 <= address < 0xA000):
                raise ValueError("Invalid finger-control mailbox in CPU1 image")
            found[name] = address
    if found.keys() != expected or len(set(found.values())) != 2:
        raise ValueError("Use the dedicated finger-control RAM image")
    return found[b"fingerCommand"], found[b"fingerState"]


class FingerController:
    """Operate both fingers through a single verified CPU1 connection."""

    def __init__(self, client, addresses, close_signs):
        self._client = client
        self._command_word, self._state_word = addresses
        self.close_signs = close_signs
        self._pending = False
        self._fields = {}
        for name in SUPPORTED_MOTORS:
            response = _command(client, "resolveAddresses", motor=name,
                                fields={field: field for field in STATUS_FIELDS})
            fields = response["fields"]
            if response.get("motor") != name or any(
                    fields[key]["words"] != size for key, size in STATUS_FIELDS.items()):
                raise RuntimeError(f"Could not verify the {name} status fields")
            self._fields[name] = fields
        if (self._fields["M1"]["flagEnableRunAndIdentify"]["address"] ==
                self._fields["M2"]["flagEnableRunAndIdentify"]["address"]):
            raise RuntimeError("M1 and M2 resolve to the same run-request address")

    def _read(self, address, words=1):
        return _command(self._client, "readData", page=0, address=address,
                        typeSize=16 * words, numValues=1)["value"]

    def _get(self, motor, field):
        info = self._fields[motor][field]
        return self._read(info["address"], info["words"])

    def status(self):
        return {
            motor: {
                "active": bool(self._get(motor, "flagRunIdentAndOnLine")),
                "fault": f"0x{self._get(motor, 'faultMtrNow.all'):04X}",
                "restart_delay_s": round(self._get(motor, "stopWaitTimeCnt") * MONITOR_TICK_SECONDS, 2),
                "encoder_count": self._get(motor, "encNow"),
            }
            for motor in SUPPORTED_MOTORS
        }

    def _send(self, command):
        if _command(self._client, "inspect", haltedPcOnly=True)["halted"]:
            raise RuntimeError("CPU1 is halted. Reboot the RAM session.")
        if command != STOP:
            self._pending = True
        _command(self._client, "writeData", page=0, address=self._command_word,
                 typeSize=16, value=command)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            if not self._read(self._command_word):
                state = self._read(self._state_word)
                if 2 <= state < len(STATES) and not any(
                        self._get(name, key)
                        for name in SUPPORTED_MOTORS
                        for key in ("flagEnableRunAndIdentify", "flagRunIdentAndOnLine")
                ):
                    self._pending = False
                    return state
            time.sleep(0.02)
        raise RuntimeError("The stop could not be confirmed. Switch off the bench supply.")

    def move(self, action, motor="both"):
        return self.execute([action, motor])

    def stop(self):
        return STATES[self._send(STOP)]

    def execute(self, words):
        if words == ["stop"]:
            return self.stop()
        if words == ["status"]:
            return self.status()
        command, signs = motion_command(words, self.close_signs)
        before = {name: self._get(name, "encNow") for name in signs}
        state = self._send(command)
        status = self.status()
        deltas = {name: (status[name]["encoder_count"] - count + 16384) % 32768 - 16384
                  for name, count in before.items()}
        result = {"result": STATES[state], "direction": signs,
                  "encoder_delta_counts": deltas, "fingers": status}
        if state in (3, 5):
            raise ValueError(f"{STATES[state]}. {json.dumps(result['fingers'])}")
        return result


@contextmanager
def hardware_session(args, close_signs):
    profile = "ti-fingers-m2-moved" if args.moved_m2 else "ti-fingers"
    directory = (args.directory or ROOT / "build" / profile).resolve()
    images = check_pair(directory)
    addresses = finger_symbols(images["cpu1"][1])
    runtime = Path(tempfile.mkdtemp(prefix="orca-fingers-"))
    server = ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
              str(ROOT / "scripts/superomegatests/start_ti_server.ps1"),
              "-RuntimeDirectory", str(runtime)]
    print(f"Debug logs: {runtime}", flush=True)
    try:
        subprocess.run([*server, "-CcsRoot", args.ccs_root, "-Port", str(args.port)], check=True)
        with ExitStack() as stack:
            cpu1 = _connect_halted(stack, args.port)
            cpu2 = _connect_halted(stack, args.port + 1)
            stage(cpu1, cpu2, images)
            _initialize(cpu1, cpu2, images, motor="M2" if args.moved_m2 else "M1")
            fingers = FingerController(cpu1, addresses, close_signs)
            try:
                yield fingers
            finally:
                if fingers._pending:
                    fingers.stop()
    finally:
        subprocess.run([*server, "-Stop"], check=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, epilog=HELP)
    parser.add_argument("--moved-m2", action="store_true", help="Use the original M1 assembly on M2")
    parser.add_argument("--directory", type=Path, help="Directory containing the finger-control RAM pair")
    parser.add_argument("--m1-close-sign", type=int, choices=(-1, 1))
    parser.add_argument("--m2-close-sign", type=int, choices=(-1, 1))
    parser.add_argument("--port", type=int, default=4544)
    parser.add_argument("--ccs-root", default=r"C:\ti\ccs1281\ccs")
    parser.add_argument("--dry-run", action="store_true", help="Show directions without opening the probe")
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    signs = {"M1": args.m1_close_sign, "M2": args.m2_close_sign}
    words = [word.lower() for word in args.command]

    try:
        if args.dry_run:
            command, selected_signs = motion_command(words, signs)
            print(json.dumps({"direction": selected_signs, "mailbox": command}))
            return
        if words and words not in (["status"], ["stop"]):
            motion_command(words, signs)
        print("Initialization briefly enables PWM on all six channels. Keep the fingers clear.",
              flush=True)
        with hardware_session(args, signs) as fingers:
            if words:
                print(json.dumps(fingers.execute(words)))
                return
            print(HELP)
            while True:
                try:
                    words = input("fingers> ").lower().split()
                except EOFError:
                    return
                if words in (["quit"], ["q"]):
                    return
                if words:
                    try:
                        print(json.dumps(fingers.execute(words)))
                    except ValueError as error:
                        print(error)
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    raise SystemExit(main())
