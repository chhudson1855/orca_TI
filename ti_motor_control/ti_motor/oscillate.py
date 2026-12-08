"""Move a TI-controlled motor back and forth by a target number of rotations."""

import argparse
from contextlib import contextmanager
import json
import math
from pathlib import Path
import subprocess
import time

from ._ram_images import check_pair
from .controller import ENCODER_FEEDBACK_FAULT, SUPPORTED_MOTORS, format_encoder_fault, wait_restart_delay
from .ram import (
    ROOT,
    load_settings,
    open_or_boot_ram_motor,
    open_or_boot_ram_motors,
    open_ram_motor,
    open_ram_motors,
    stop_dss_server,
)

COUNTS_PER_TURN = 32768
HALF_TURN_COUNTS = COUNTS_PER_TURN // 2


def parse_motors(value):
    """Parse --motor values ('M1', 'M2', 'BOTH', or 'M1,M2') into an ordered tuple."""
    text = str(value).strip().upper()
    if text == "BOTH":
        return SUPPORTED_MOTORS
    parts = [part.strip() for part in text.split(",") if part.strip()]
    if not parts or any(part not in SUPPORTED_MOTORS for part in parts):
        raise ValueError(f"Unsupported motor selection {value!r}. Choose M1, M2, or both.")
    return tuple(dict.fromkeys(parts))


def unwrap_encoder_delta(now, prev):
    """Return signed shortest-path encoder delta across the 15-bit wrap boundary."""
    return (int(now) - int(prev) + HALF_TURN_COUNTS) % COUNTS_PER_TURN - HALF_TURN_COUNTS


def resolve_ram_directory(directory=None, *, moved_m2=False):
    """Select the requested RAM build directory."""
    if directory is not None:
        return Path(directory).resolve()
    profile = "ti-ram-m2-moved" if moved_m2 else "ti-ram"
    return (ROOT / "build" / profile).resolve()


@contextmanager
def managed_ram_motor(*, directory, port, ccs_root, motor, staged=False, keep_server=False, clear_faults=False):
    """Open an initialized MotorController, reusing an active DSS server or booting one."""
    if staged:
        with open_ram_motor(directory=directory, port=port, restore_settings=True, motor=motor) as ctrl:
            yield ctrl
        return

    extra = {"clear_faults": True} if clear_faults else {}
    with open_or_boot_ram_motor(
        directory=directory,
        port=port,
        ccs_root=ccs_root,
        restore_settings=True,
        motor=motor,
        keep_server=keep_server,
        **extra,
    ) as ctrl:
        yield ctrl


@contextmanager
def managed_ram_motors(*, directory, port, ccs_root, motors, staged=False, keep_server=False, clear_faults=False):
    """Open initialized MotorControllers for one or more CPU1 channels."""
    if len(motors) == 1:
        with managed_ram_motor(
            directory=directory,
            port=port,
            ccs_root=ccs_root,
            motor=motors[0],
            staged=staged,
            keep_server=keep_server,
            clear_faults=clear_faults,
        ) as ctrl:
            yield [ctrl]
        return

    if staged:
        with open_ram_motors(directory=directory, port=port, restore_settings=True, motors=motors) as ctrls:
            yield ctrls
        return

    extra = {"clear_faults": True} if clear_faults else {}
    with open_or_boot_ram_motors(
        directory=directory,
        port=port,
        ccs_root=ccs_root,
        restore_settings=True,
        motors=motors,
        keep_server=keep_server,
        **extra,
    ) as ctrls:
        yield ctrls


def _check_fault(motor):
    fault_now = motor.get("faultMtrNow")
    if fault_now:
        detail = format_encoder_fault(motor) if (fault_now & ENCODER_FEEDBACK_FAULT) else ""
        raise RuntimeError(f"{motor.motor} fault during motion: 0x{fault_now:04X}{detail}")
    fault_use = motor.get("faultMtrUse")
    if fault_use:
        detail = format_encoder_fault(motor) if (fault_use & ENCODER_FEEDBACK_FAULT) else ""
        raise RuntimeError(f"{motor.motor} latched fault during motion: 0x{fault_use:04X}{detail}")


def _validate_cycle_args(cycles, speed_hz, dwell_s, cycle_delay_s):
    if cycles < 0:
        raise ValueError("cycles must be >= 0 (0 means continuous until Ctrl+C)")
    if not math.isfinite(speed_hz) or speed_hz <= 0:
        raise ValueError("speed_hz must be positive")
    if not math.isfinite(dwell_s) or dwell_s < 0:
        raise ValueError("dwell_s must be >= 0")
    if cycle_delay_s is not None and (not math.isfinite(cycle_delay_s) or cycle_delay_s < 0):
        raise ValueError("cycle_delay_s must be >= 0")


def oscillate_rotations(
    motor,
    *,
    rotations=3.0,
    cycles=1,
    speed_hz=5.0,
    poll_s=0.0,
    dwell_s=0.0,
    cycle_delay_s=None,
    leg_timeout_s=None,
    on_event=None,
):
    """Move the motor back and forth by ``rotations`` turns for ``cycles`` round trips.

    Maintains closed-loop enable across reversals to avoid the firmware's ~10 s
    restart delay, and detects encoder polarity automatically on the first move.
    """
    if not math.isfinite(rotations) or rotations <= 0:
        raise ValueError("rotations must be positive")
    _validate_cycle_args(cycles, speed_hz, dwell_s, cycle_delay_s)
    if not math.isfinite(poll_s) or poll_s < 0:
        raise ValueError("poll_s must be >= 0")
    if speed_hz * poll_s > 0.25:
        raise ValueError(
            f"speed_hz ({speed_hz}) * poll_s ({poll_s}) exceeds 0.25 rev/poll; "
            "lower --speed or --poll-ms to prevent encoder wrap aliasing"
        )
    between_delay_s = dwell_s if cycle_delay_s is None else cycle_delay_s

    target_counts = max(1, round(rotations * COUNTS_PER_TURN))
    sign_threshold = min(1024, max(64, target_counts // 4))
    max_safe_step = int(COUNTS_PER_TURN * 0.45)
    if leg_timeout_s is None:
        leg_timeout_s = max(15.0, 2.0 * rotations / speed_hz + 5.0)
    elif not math.isfinite(leg_timeout_s) or leg_timeout_s <= 0:
        raise ValueError("leg_timeout_s must be positive")

    prev_count = motor.get_position("counts")
    raw_accum = 0
    encoder_sign = None
    direction = 1.0
    completed_cycles = 0
    sample_count = 0
    leg_started = time.monotonic()

    def sample(*, force_fault_check=False):
        nonlocal prev_count, raw_accum, encoder_sign, sample_count
        now_count = motor.get_position("counts")
        sample_count += 1
        if force_fault_check or sample_count % 10 == 0:
            _check_fault(motor)
        delta = unwrap_encoder_delta(now_count, prev_count)
        if abs(delta) > max_safe_step:
            raise RuntimeError(
                f"{motor.motor} encoder step {delta} counts in one poll is too close to the "
                "half-turn wrap limit; lower --speed or --poll-ms"
            )
        raw_accum += delta
        prev_count = now_count
        if encoder_sign is None and abs(raw_accum) >= sign_threshold:
            encoder_sign = 1 if raw_accum > 0 else -1
        if encoder_sign is not None:
            return encoder_sign * raw_accum
        return abs(raw_accum)

    def pause_while_polling(duration_s):
        if duration_s <= 0:
            return sample(force_fault_check=True)
        motor.set_velocity(0.0)
        deadline = time.monotonic() + duration_s
        pos = sample(force_fault_check=True)
        while time.monotonic() < deadline:
            if poll_s > 0:
                time.sleep(min(poll_s, max(0.0, deadline - time.monotonic())))
            pos = sample()
        return pos

    reverse_limit = -max(2048, target_counts // 4)
    started = False
    try:
        motor.set_velocity(direction * speed_hz)
        motor.start()
        started = True
        if on_event:
            on_event("start", {"cycle": 1, "direction": direction, "speed_hz": speed_hz, "target_counts": target_counts})
        while True:
            if poll_s > 0:
                time.sleep(poll_s)
            pos_counts = sample()

            if time.monotonic() - leg_started > leg_timeout_s:
                raise RuntimeError(
                    f"{motor.motor} did not reach turnaround within {leg_timeout_s:.1f} s "
                    f"(position {pos_counts / COUNTS_PER_TURN:.3f} turns)"
                )

            if completed_cycles == 0 and direction > 0 and encoder_sign is not None and pos_counts < reverse_limit:
                raise RuntimeError(
                    f"{motor.motor} moved opposite the locked encoder polarity "
                    f"({pos_counts / COUNTS_PER_TURN:.3f} turns); aborting"
                )

            if direction > 0 and pos_counts >= target_counts:
                _check_fault(motor)
                if on_event:
                    on_event("turnaround", {"cycle": completed_cycles + 1, "turns": pos_counts / COUNTS_PER_TURN})
                pause_while_polling(dwell_s)
                direction = -1.0
                leg_started = time.monotonic()
                motor.set_velocity(direction * speed_hz)
            elif direction < 0 and pos_counts <= 0:
                _check_fault(motor)
                completed_cycles += 1
                if on_event:
                    on_event("cycle_done", {"cycle": completed_cycles, "turns": pos_counts / COUNTS_PER_TURN})
                if cycles and completed_cycles >= cycles:
                    motor.stop()
                    return {
                        "motor": motor.motor,
                        "completed_cycles": completed_cycles,
                        "final_turns": pos_counts / COUNTS_PER_TURN,
                        "encoder_sign": encoder_sign,
                    }
                pause_while_polling(between_delay_s)
                direction = 1.0
                leg_started = time.monotonic()
                motor.set_velocity(direction * speed_hz)
    except BaseException:
        if started:
            try:
                motor.stop()
            except (OSError, RuntimeError):
                pass
        raise


def oscillate_timed(
    motor,
    *,
    stroke_s,
    cycles=1,
    speed_hz=5.0,
    dwell_s=0.0,
    cycle_delay_s=None,
    fault_poll_s=0.05,
    direction_signs=None,
    on_event=None,
):
    """Move one or more motors back and forth using timed strokes instead of JTAG encoder unwrapping.

    Avoids single-turn encoder wrap aliasing at 5+ Hz while keeping drives enabled
    across reversals and checking faults on all axes throughout each stroke and delay.
    """
    if not math.isfinite(stroke_s) or stroke_s <= 0:
        raise ValueError("stroke_s must be positive")
    _validate_cycle_args(cycles, speed_hz, dwell_s, cycle_delay_s)
    if not math.isfinite(fault_poll_s) or fault_poll_s < 0:
        raise ValueError("fault_poll_s must be >= 0")
    between_delay_s = dwell_s if cycle_delay_s is None else cycle_delay_s

    motors = list(motor) if isinstance(motor, (list, tuple)) else [motor]
    if not motors:
        raise ValueError("At least one motor is required")
    signs = {}
    for item in motors:
        sign = float((direction_signs or {}).get(item.motor, 1.0))
        if sign not in (-1.0, 1.0):
            raise ValueError(f"Direction sign for {item.motor} must be 1 or -1")
        signs[item.motor] = sign

    def set_all(signed_hz):
        for item in motors:
            item.set_velocity(signed_hz * signs[item.motor])

    def stop_all(targets, *, suppress_errors=False):
        first_error = None
        for item in targets:
            try:
                item.stop()
            except (OSError, RuntimeError) as error:
                if first_error is None:
                    first_error = error
        if first_error is not None and not suppress_errors:
            raise first_error

    def wait_checking_faults(duration_s):
        for item in motors:
            _check_fault(item)
        if duration_s <= 0:
            return
        deadline = time.monotonic() + duration_s
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            step = remaining if fault_poll_s <= 0 else min(fault_poll_s, remaining)
            time.sleep(step)
            for item in motors:
                _check_fault(item)

    started = []
    completed_cycles = 0
    try:
        set_all(speed_hz)
        for item in motors:
            item.start()
            started.append(item)
        if on_event:
            start_info = {"cycle": 1, "direction": 1.0, "speed_hz": speed_hz, "stroke_s": stroke_s}
            if len(motors) > 1:
                start_info["motors"] = [item.motor for item in motors]
            on_event("start", start_info)
        while True:
            wait_checking_faults(stroke_s)
            if on_event:
                on_event("turnaround", {"cycle": completed_cycles + 1, "stroke_s": stroke_s})
            if dwell_s > 0:
                set_all(0.0)
                wait_checking_faults(dwell_s)
            set_all(-speed_hz)

            wait_checking_faults(stroke_s)
            completed_cycles += 1
            if on_event:
                on_event("cycle_done", {"cycle": completed_cycles, "stroke_s": stroke_s})
            if cycles and completed_cycles >= cycles:
                stop_all(started)
                summary = {
                    "mode": "timed",
                    "completed_cycles": completed_cycles,
                    "stroke_s": stroke_s,
                    "speed_hz": speed_hz,
                }
                if len(motors) == 1:
                    summary["motor"] = motors[0].motor
                else:
                    summary["motors"] = [item.motor for item in motors]
                return summary
            if between_delay_s > 0:
                set_all(0.0)
                wait_checking_faults(between_delay_s)
            set_all(speed_hz)
    except BaseException:
        if started:
            stop_all(started, suppress_errors=True)
        raise


def build_parser():
    settings = load_settings()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rotations", type=float, default=3.0, help="Rotations per stroke (default: 3.0)")
    parser.add_argument("--cycles", type=int, default=1,
                        help="Back-and-forth cycles; 0 runs until Ctrl+C (default: 1)")
    parser.add_argument("--speed", type=float, default=5.0,
                        help="Velocity magnitude in electrical Hz (default: 5.0)")
    parser.add_argument("--timed", action="store_true",
                        help="Use timed strokes instead of JTAG encoder unwrapping (recommended at 5+ Hz)")
    parser.add_argument("--stroke-s", type=float,
                        help="Seconds per stroke (implies --timed; default in --timed is rotations / speed)")
    parser.add_argument("--motor", default=None,
                        help="Motor channel(s) on CPU1: M1, M2, or both (default: M1; M2 with --moved-m2)")
    parser.add_argument("--m2-invert", action="store_true",
                        help="Run M2 with opposite velocity polarity to M1 (useful for mirrored motors)")
    parser.add_argument("--moved-m2", action="store_true",
                        help="Use build/ti-ram-m2-moved and target M2")
    parser.add_argument("--directory", type=Path, help="Override RAM build directory")
    parser.add_argument("--staged", action="store_true",
                        help="Connect to an already-staged Boot RAM session instead of launching the server")
    parser.add_argument("--keep-server", action="store_true",
                        help="Keep the TI DSS server running after exit so subsequent runs reattach in ~1-2 s")
    parser.add_argument("--stop-server", action="store_true",
                        help="Stop the persistent TI DSS server for --port and exit")
    parser.add_argument("--clear-faults", action="store_true",
                        help="Clear recoverable latched faults (when spi_framing_fault=0) before starting")
    parser.add_argument("--port", type=int, default=settings["Port"],
                        help=f"Base DSS server port (default: {settings['Port']})")
    parser.add_argument("--ccs-root", default=settings["CcsRoot"],
                        help=f"CCS installation root (default: {settings['CcsRoot']})")
    parser.add_argument("--poll-ms", type=float, default=0.0, help="Extra poll delay in ms (default: 0.0)")
    parser.add_argument("--dwell-ms", type=float, default=0.0, help="Pause at each turnaround in ms (default: 0.0)")
    parser.add_argument("--cycle-delay-ms", type=float,
                        help="Pause at 0 Hz between cycles in ms (default: same as --dwell-ms)")
    parser.add_argument("--timeout", type=float, help="Per-leg timeout in seconds")
    parser.add_argument("--dry-run", action="store_true", help="Verify RAM images and print plan without hardware")
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.motor is None:
        motors = ("M2",) if args.moved_m2 else ("M1",)
    else:
        try:
            motors = parse_motors(args.motor)
        except ValueError as error:
            parser.error(str(error))
    if args.moved_m2 and args.motor is not None and motors != ("M2",) and args.directory is None:
        parser.error("--moved-m2 targets M2 only; pass --directory to override")
    if args.m2_invert and "M2" not in motors:
        parser.error("--m2-invert requires M2 to be selected (use --motor both or --motor M2)")

    directory = resolve_ram_directory(args.directory, moved_m2=args.moved_m2)
    timed_mode = args.timed or args.stroke_s is not None
    if len(motors) > 1 and not timed_mode and not args.stop_server:
        parser.error("--motor both requires --timed or --stroke-s")

    if not math.isfinite(args.rotations) or args.rotations <= 0:
        parser.error("--rotations must be positive")
    if args.cycles < 0:
        parser.error("--cycles must be >= 0")
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed must be positive")
    if args.stroke_s is not None and (not math.isfinite(args.stroke_s) or args.stroke_s <= 0):
        parser.error("--stroke-s must be positive")
    if not math.isfinite(args.poll_ms) or args.poll_ms < 0:
        parser.error("--poll-ms must be >= 0")
    if not math.isfinite(args.dwell_ms) or args.dwell_ms < 0:
        parser.error("--dwell-ms must be >= 0")
    if args.cycle_delay_ms is not None and (not math.isfinite(args.cycle_delay_ms) or args.cycle_delay_ms < 0):
        parser.error("--cycle-delay-ms must be >= 0")
    if args.timeout is not None and (not math.isfinite(args.timeout) or args.timeout <= 0):
        parser.error("--timeout must be positive")
    if not 1024 <= args.port <= 65534:
        parser.error("--port must be between 1024 and 65534")
    if args.stop_server and (args.staged or args.keep_server):
        parser.error("--stop-server cannot be combined with --staged or --keep-server")
    if args.keep_server and args.staged:
        parser.error("--keep-server cannot be combined with --staged")
    if not timed_mode and args.speed * (args.poll_ms / 1000.0) > 0.25:
        parser.error("--speed * (--poll-ms / 1000) must be <= 0.25 rev/poll to avoid encoder wrap aliasing")

    stroke_s = args.stroke_s if args.stroke_s is not None else args.rotations / args.speed
    cycle_delay_ms = args.dwell_ms if args.cycle_delay_ms is None else args.cycle_delay_ms
    direction_signs = {"M2": -1.0} if args.m2_invert else None

    try:
        if args.stop_server:
            stop_dss_server(port=args.port)
            return 0

        if args.dry_run:
            check_pair(directory)
            plan = {
                "directory": str(directory),
                "mode": "timed" if timed_mode else "encoder",
                "rotations": args.rotations,
                "target_counts": round(args.rotations * COUNTS_PER_TURN),
                "cycles": args.cycles,
                "speed_hz": args.speed,
                "poll_ms": args.poll_ms,
                "dwell_ms": args.dwell_ms,
                "cycle_delay_ms": cycle_delay_ms,
                "staged": args.staged,
                "keep_server": args.keep_server,
                "port": args.port,
            }
            if len(motors) == 1:
                plan["motor"] = motors[0]
            else:
                plan["motors"] = list(motors)
            if args.m2_invert:
                plan["m2_invert"] = True
            if timed_mode:
                plan["stroke_s"] = stroke_s
            print(json.dumps(plan, indent=2))
            return 0

        if args.speed < 5.0:
            print(f"Warning: {args.speed:g} Hz is below the 5.0 Hz Leadshine nominal minimum.", flush=True)
        print("Initialization briefly enables PWM on all six channels. Keep mechanisms clear.", flush=True)

        def log_event(name, info):
            print(f"[{name}] {json.dumps(info)}", flush=True)

        def _read_crc_errors(ctrl):
            getter = getattr(ctrl, "get_encoder_status", None)
            if getter is None:
                return None
            try:
                return getter().get("crc_errors")
            except (OSError, RuntimeError, ValueError, KeyError):
                return None

        with managed_ram_motors(
            directory=directory,
            port=args.port,
            ccs_root=args.ccs_root,
            motors=motors,
            staged=args.staged,
            keep_server=args.keep_server,
            clear_faults=args.clear_faults,
        ) as active_motors:
            for item in active_motors:
                try:
                    wait_restart_delay(item)
                except KeyError:
                    pass
            crc_before = {item.motor: _read_crc_errors(item) for item in active_motors}
            if timed_mode:
                target = active_motors[0] if len(active_motors) == 1 else active_motors
                summary = oscillate_timed(
                    target,
                    stroke_s=stroke_s,
                    cycles=args.cycles,
                    speed_hz=args.speed,
                    dwell_s=args.dwell_ms / 1000.0,
                    cycle_delay_s=cycle_delay_ms / 1000.0,
                    fault_poll_s=(args.poll_ms / 1000.0) if args.poll_ms > 0 else 0.05,
                    direction_signs=direction_signs,
                    on_event=log_event,
                )
            else:
                summary = oscillate_rotations(
                    active_motors[0],
                    rotations=args.rotations,
                    cycles=args.cycles,
                    speed_hz=args.speed,
                    poll_s=args.poll_ms / 1000.0,
                    dwell_s=args.dwell_ms / 1000.0,
                    cycle_delay_s=cycle_delay_ms / 1000.0,
                    leg_timeout_s=args.timeout,
                    on_event=log_event,
                )
            crc_after = {item.motor: _read_crc_errors(item) for item in active_motors}
            deltas = {
                name: (crc_after[name] - crc_before[name]) & 0xFFFF
                for name in crc_before
                if crc_before[name] is not None and crc_after[name] is not None
            }
            if summary is not None and deltas:
                if len(active_motors) == 1:
                    summary["crc_errors_delta"] = next(iter(deltas.values()))
                else:
                    summary["crc_errors_delta"] = deltas
            print(json.dumps(summary, indent=2), flush=True)
            return 0
    except KeyboardInterrupt:
        print("\nInterrupted; motor stop and settings restore requested.", flush=True)
        return 130
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    raise SystemExit(main())
