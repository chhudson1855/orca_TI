"""Build or collect the dedicated RAM-only M1 speed cutoff trace."""

import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import time

from build_ram import COMPILER, HERE, ROOT, build, replace_once
from ti_motor import open_ram_motor
from ti_motor._ram_images import check_pair
from ti_motor.controller import _command

DIRECTORY = ROOT / "build/ti-m1-speed-window"
SAMPLE = struct.Struct("<II4f8H")
MAX_SAMPLES = 301
NO_WINDOW = 0xFFFF
CUTOFF_COUNTS = 2949
STOP_REASONS = {
    2: "timed_stop", 3: "arm_refused", 4: "estimate_limit",
    5: "motor_fault", 6: "request_cleared", 7: "encoder_count_limit",
}
FLAG_NAMES = ("has_valid_sample", "spi_framing_fault", "feedback_lost_while_running",
              "active", "speed_loop_enabled", "snapshot_interrupted")
SYMBOLS = {
    "benchCommand": 2, "benchState": 2, "benchSamples": 2, "benchBefore": 2,
    "benchDelta": 2, "benchClockHz": 4, "benchTrace": MAX_SAMPLES * SAMPLE.size,
}


def prepare_speed_window(root):
    main = root / "sys_main.c"
    code = replace_once(main.read_text(), "HAL_DRV_Handle DrvHandle;",
                        "HAL_DRV_Handle DrvHandle;\n\n" + (HERE / "speed_window.c").read_text())
    code = replace_once(code, "            runMotor1Control(motorHandle_M1);",
                        "            benchTick();\n            runMotor1Control(motorHandle_M1);")
    main.write_text(code)


def capture_symbols(data):
    """Resolve and size-check capture symbols from the verified C28x ELF, not a map."""
    header = struct.unpack_from("<16sHHIIIIIHHHHHH", data)
    sections = [struct.unpack_from("<10I", data, header[6] + i * header[11])
                for i in range(header[12])]
    symtab, = (section for section in sections if section[1] == 2)
    names = sections[symtab[6]]
    strings = data[names[4]:names[4] + names[5]]
    found = {}
    for symbol in struct.iter_unpack("<IIIBBH", data[symtab[4]:symtab[4] + symtab[5]]):
        start, address, size, info, _, section = symbol
        name = strings[start:].split(b"\0", 1)[0].decode()
        if name not in SYMBOLS:
            continue
        low, high = (0x10000, 0x12000) if name == "benchTrace" else (0x8000, 0xA000)
        if (info & 0x0F != 1 or not 0 < section < len(sections) or name in found or
                size != SYMBOLS[name] or not low <= address < address + size // 2 <= high):
            raise ValueError(f"Bad capture symbol: {name}")
        found[name] = address
    if found.keys() != SYMBOLS.keys():
        raise ValueError("This RAM image does not contain the speed window capture")
    return found


def wrapped_delta(before, after):
    delta = after - before
    if delta > 16384:
        return delta - 32768
    if delta < -16384:
        return delta + 32768
    return delta


def decode_flags(flags):
    return {name: bool(flags & (1 << bit)) for bit, name in enumerate(FLAG_NAMES)}


def decode_result(data, clock_hz, state, before_index, trigger_delta):
    if clock_hz <= 0 or state not in STOP_REASONS:
        raise ValueError("Invalid clock or nonterminal pulse state")
    rows = []
    for fields in SAMPLE.iter_unpack(data):
        ticks, isr, ramped, speed, demand, iq, count, peer, flags, peer_flags, rejected, crc, fault, mode = fields
        if max(count, peer) >= 32768 or (rows and ticks <= rows[-1]["elapsed_ticks"]):
            raise ValueError("Invalid encoder count or nonmonotonic trace time")
        rows.append(dict(elapsed_ticks=ticks, elapsed_ms=ticks * 1000 / clock_hz,
                         isr_count=isr, ramped_hz=ramped, estimated_hz=speed, demand_a=demand,
                         measured_iq_a=iq, encoder_count=count, peer_count=peer,
                         encoder_flags=decode_flags(flags), peer_flags=decode_flags(peer_flags),
                         consecutive_rejected_frames=rejected,
                         crc_errors=crc, motor_fault=fault, motor_state=mode))
    if len(rows) > MAX_SAMPLES or bool(rows) != (state != 3):
        raise ValueError("Unexpected sample count for pulse state")
    trigger = None
    if state == 7:
        after_index = len(rows) - 1
        if not (after_index % 20 == 19 and before_index == max(0, after_index - 20)):
            raise ValueError("Invalid cutoff window indices")
        before, after = rows[before_index], rows[after_index]
        delta = wrapped_delta(before["encoder_count"], after["encoder_count"])
        if delta != trigger_delta or abs(delta) <= CUTOFF_COUNTS:
            raise ValueError("Captured endpoints do not reproduce the firmware cutoff")
        ticks = after["elapsed_ticks"] - before["elapsed_ticks"]
        integral = sum((a["estimated_hz"] + b["estimated_hz"]) * (b["elapsed_ticks"] - a["elapsed_ticks"]) / 2
                       for a, b in zip(rows[before_index:after_index], rows[before_index + 1:]))
        trigger = dict(before_index=before_index, after_index=after_index, before=before, after=after,
                       wrapped_delta_counts=delta, window_ms=ticks * 1000 / clock_hz,
                       shaft_rpm=-60 * delta * clock_hz / (32768 * ticks),
                       mean_estimated_hz=integral / ticks)
    elif before_index != NO_WINDOW:
        raise ValueError("Non-encoder stop reported an encoder cutoff window")
    return dict(pulse_state=state, stop_reason=STOP_REASONS[state], timer_hz=clock_hz,
                cutoff_counts=CUTOFF_COUNTS, trigger=trigger, samples=rows)


def read_word(client, address, size=16):
    return int(_command(client, "readData", page=0, address=address, typeSize=size,
                        numValues=1)["value"]) & ((1 << size) - 1)


def download(motor, addresses):
    client = motor._client
    state = read_word(client, addresses["benchState"])
    count = read_word(client, addresses["benchSamples"])
    if state not in STOP_REASONS or count > MAX_SAMPLES:
        raise RuntimeError(f"No finished capture: state={state}, samples={count}")
    raw = bytearray()
    for start in range(0, count, 16):
        values = min(16, count - start) * (SAMPLE.size // 4)
        reply = _command(client, "readDataArray", page=0,
                         address=addresses["benchTrace"] + start * (SAMPLE.size // 2),
                         typeSize=32, numValues=values)["value"]
        words = [int(value) & 0xFFFFFFFF for value in reply.split(",")]
        if len(words) != values:
            raise RuntimeError("Short capture read")
        raw.extend(struct.pack(f"<{values}I", *words))
    delta = read_word(client, addresses["benchDelta"])
    return decode_result(raw, read_word(client, addresses["benchClockHz"], 32), state,
                         read_word(client, addresses["benchBefore"]), delta - 65536 if delta >= 32768 else delta)


def verify_idle(motor, addresses):
    status = motor.get_status()
    encoder = motor.get_encoder_status()
    if (not 21.6 <= status["VdcBus_V"] <= 26.4 or status["flagRunIdentAndOnLine"] or
            status["flagEnableRunAndIdentify"] or status["faultMtrNow"] or status["faultMtrUse"] or
            not 0 < motor.get_current_limit() <= 0.301 or motor.get("flagEnableRestart") or
            motor.get("stopWaitTimeCnt") or not encoder["has_valid_sample"] or
            encoder["spi_framing_fault"] or encoder["feedback_lost_while_running"] or
            encoder["consecutive_rejected_frames"] or
            any(read_word(motor._client, addresses[name]) for name in ("benchState", "benchCommand"))):
        raise RuntimeError(f"M1 idle checks failed. Pulse skipped. {status} {encoder}")


def run_capture(directory, port, result_path):
    images = check_pair(directory)
    addresses = capture_symbols(images["cpu1"][1])
    if result_path.exists():
        raise FileExistsError(result_path)
    if not result_path.parent.is_dir():
        raise FileNotFoundError(result_path.parent)
    if input("Powered initialization follows. Are you watching at the bench and able "
             "to cut motor power? Type READY to confirm: ").strip() != "READY":
        raise RuntimeError("Pulse cancelled")
    with open_ram_motor(directory=directory, port=port) as motor:
        verify_idle(motor, addresses)
        if input("M1 idle checks passed. Type READY when the independent recorder and "
                 "bench stop are ready: ").strip() != "READY":
            raise RuntimeError("Pulse cancelled")
        print("15-second warning: M1 3 Hz pulse (300 ms firmware deadline).", flush=True)
        time.sleep(10)
        print("5-second warning: M1 pulse about to start.", flush=True)
        time.sleep(5)
        verify_idle(motor, addresses)
        with result_path.open("x") as file:
            try:
                _command(motor._client, "writeData", page=0,
                         address=addresses["benchCommand"], typeSize=16, value=1)
                time.sleep(0.5)
            finally:
                try:
                    _command(motor._client, "writeData", page=0,
                             address=addresses["benchCommand"], typeSize=16, value=0)
                finally:
                    motor.stop()
            result = download(motor, addresses)
            result["stopped"] = motor.get_status()
            result["cpu1_sha256"] = hashlib.sha256(images["cpu1"][1]).hexdigest()
            json.dump(result, file, indent=2)
            file.write("\n")
        if result["stopped"]["flagRunIdentAndOnLine"] or result["stopped"]["flagEnableRunAndIdentify"]:
            raise RuntimeError("M1 did not confirm inactive. Cut motor power.")
        print(f"M1 inactive; {result['stop_reason']}; trace saved to {result_path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, default=DIRECTORY)
    actions = parser.add_subparsers(dest="action", required=True)
    builder = actions.add_parser("build", help="offline; create a new diagnostic build directory")
    builder.add_argument("--compiler", type=Path, default=COMPILER)
    runner = actions.add_parser("run", help="supervised bench only; one shot from an already staged pair")
    runner.add_argument("--port", type=int, default=4444)
    runner.add_argument("--result", type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.action == "build":
            args.directory.mkdir(parents=True, exist_ok=False)
            build(args.directory, args.compiler, cpu1_patch=prepare_speed_window)
            capture_symbols(check_pair(args.directory)["cpu1"][1])
        else:
            run_capture(args.directory, args.port, args.result)
    except subprocess.CalledProcessError:
        raise SystemExit(f"RAM build failed. See CPU1/CPU2 build.log under {args.directory}") from None
    except (OSError, RuntimeError, ValueError) as error:
        raise SystemExit(str(error)) from None


if __name__ == "__main__":
    main()
