"""Expose the Python motor calls in a terminal or at the ti-motor prompt."""

import argparse
import inspect
import json
import os
import shlex

from .controller import (
    ENCODER_FEEDBACK_FAULT,
    MONITOR_TICK_SECONDS,
    MOTOR_FIELDS_INFO,
    RUN_REQUEST,
    SUPPORTED_MOTORS,
    MotorController,
)
from .ram import open_ram_motor

COMMANDS = {
    "get": "get FIELD",
    "set": "set FIELD VALUE",
    "get_position": "get_position [turns|degrees|radians|counts]",
    "get_velocity": "get_velocity",
    "get_velocity_target": "get_velocity_target",
    "set_velocity": "set_velocity HZ [cw|ccw]",
    "set_direction": "set_direction cw|ccw",
    "get_current": "get_current",
    "get_current_limit": "get_current_limit",
    "set_current_limit": "set_current_limit AMPS",
    "get_status": "get_status",
    "get_encoder_status": "get_encoder_status",
    "start": "start",
    "stop": "stop",
    "oscillate": "oscillate [ROTATIONS] [CYCLES] [SPEED_HZ]",
    "reset": "reset [FIELD]",
}


def _parse_call(tokens):
    name, *args = tokens
    name = name.lower() if name not in MOTOR_FIELDS_INFO else name
    if name == "read":
        name = "get"
    elif name in MOTOR_FIELDS_INFO:
        name, args = "set", [name, *args]
    if name not in COMMANDS:
        raise ValueError(f"Unknown motor command {name!r}. Type help for commands.")
    try:
        inspect.signature(getattr(MotorController, name)).bind(None, *args)
    except TypeError:
        raise ValueError(f"Usage: {COMMANDS[name]}") from None
    return name, args


def _invoke(motor, name, args):
    if name == "get" and args == ["all"]:
        return {field: motor.get(field) for field in motor.fields}
    return getattr(motor, name)(*args)


def _display(result):
    if isinstance(result, dict):
        print(json.dumps(result, indent=2))
    elif result is None:
        print("OK")
    else:
        print(result)


def run_console(motor):
    label = getattr(motor, "motor", "M1")
    print(f"{label} ready. Type help for commands, stop to stop {label}, or exit to finish.")
    while True:
        try:
            line = input(f"ti-motor ({label})> ")
        except EOFError:
            return
        try:
            tokens = shlex.split(line)
            if not tokens:
                continue
            command = tokens[0].lower()
            if command in ("exit", "quit"):
                return
            if command == "help":
                print("\n".join(COMMANDS.values()))
                print("get all   read FIELD   FIELD VALUE   clear   exit")
                for field, (address, _, description) in motor.fields.items():
                    print(f"  {field:24} 0x{address:08X}  {description}")
            elif command == "clear":
                os.system("cls" if os.name == "nt" else "clear")
            else:
                name, args = _parse_call(tokens)
                result = _invoke(motor, name, args)
                if command == "read" and args != ["all"]:
                    print(f"  {args[0]} = {result}")
                elif tokens[0] in MOTOR_FIELDS_INFO:
                    print(f"Set {args[0]} -> {args[1]}")
                else:
                    _display(result)
        except ValueError as error:
            print(error)


def run_easy_controls(motor):
    """Operate the selected motor using the same session and commands as the motor console."""
    label = getattr(motor, "motor", "M1")
    print(f"\n{label} Easy Controls")
    print(f"Target speed {motor.get_velocity_target():g} Hz")
    print("1  Start")
    print("2  Stop")
    print("3  Change speed")
    print("4  Show live readings")
    print("Q  Stop and exit")
    while True:
        try:
            action = input(f"{label} [1 Start / 2 Stop / 3 Speed / 4 Status / Q]> ").strip().lower()
            if action == "q":
                return
            if action == "1":
                target = motor.get_velocity_target()
                motor.start()
                print(f"Run requested at {target:g} Hz.")
            elif action == "2":
                motor.stop()
                print("Stop confirmed by the controller.")
            elif action == "3":
                target = motor.get_velocity_target()
                value = input(
                    f"New target in electrical Hz; add cw or ccw if wanted "
                    f"(Enter keeps {target:g} Hz)> "
                ).strip()
                if value:
                    parts = value.split()
                    if len(parts) == 1:
                        motor.set_velocity(parts[0])
                    elif len(parts) == 2:
                        motor.set_velocity(parts[0], parts[1])
                    else:
                        raise ValueError("Enter a speed, optionally followed by cw or ccw.")
                    print(f"Target set to {motor.get_velocity_target():g} Hz.")
            elif action == "4":
                status = motor.get_status()
                active = "Active" if status["flagRunIdentAndOnLine"] else "Inactive"
                requested = "on" if status[RUN_REQUEST] else "off"
                print(f"{active} (run request {requested})")
                target = motor.get_velocity_target()
                ramped = motor.get("speed_int_Hz")
                measured = motor.get_velocity()
                filtered = motor.get("speedFilter_Hz")
                print(f"Speed (electrical Hz)  target {target:g}, ramped {ramped:.3f}, "
                      f"measured {measured:.3f}, filtered {filtered:.3f}")
                current = motor.get_current()
                demand = motor.get("IsRef_A")
                limit = motor.get_current_limit()
                print(f"Current (A)  measured {current:.3f}, demand {demand:.3f}, limit {limit:g}")
                print(f"DC bus {status['VdcBus_V']:.2f} V, controller state {motor.get('motorState')}, "
                      f"encoder count {motor.get_position('counts')}")
                print(f"Faults now 0x{status['faultMtrNow']:04X}, active 0x{status['faultMtrUse']:04X}")
                if (status["faultMtrNow"] | status["faultMtrUse"]) & ENCODER_FEEDBACK_FAULT:
                    print("Encoder feedback fault (0x1000)")
                    try:
                        encoder = motor.get_encoder_status()
                    except RuntimeError as error:
                        print(f"Encoder details unavailable. {error}")
                    else:
                        print(f"Encoder SPI framing fault {encoder['spi_framing_fault']}, "
                              f"feedback lost during run {encoder['feedback_lost_while_running']}, "
                              f"valid sample seen {encoder['has_valid_sample']}")
                        print(f"Encoder rejected frames in a row {encoder['consecutive_rejected_frames']}, "
                              f"CRC error counter {encoder['crc_errors']}")
                delay = motor.get("stopWaitTimeCnt") * MONITOR_TICK_SECONDS
                print(f"Restart delay remaining {delay:.1f} s")
            else:
                print("Choose 1, 2, 3, 4, or Q.")
        except EOFError:
            return
        except ValueError as error:
            print(error)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, epilog="Motor calls: " + ", ".join(COMMANDS.values()))
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--program", help="Matching executable for an initialized CPU1")
    target.add_argument("--ram-dir", help="RAM image directory after Boot RAM succeeds")
    parser.add_argument("--port", type=int, default=4444)
    parser.add_argument("--motor", type=str.upper, choices=SUPPORTED_MOTORS, default="M1",
                        help="Motor channel on CPU1 (M1 or M2)")
    parser.add_argument("--resume", action="store_true", help="Resume verified CPU1 when using --program")
    parser.add_argument("--interactive", action="store_true", help="Stay at the prompt after the initial call")
    parser.add_argument("--easy", action="store_true", help="Open the numbered motor controls")
    parser.add_argument("command", nargs=argparse.REMAINDER, help="Motor function and positional parameters")
    args = parser.parse_args(argv)
    if args.ram_dir and args.resume:
        parser.error("--resume applies to --program")
    if args.easy and args.command:
        parser.error("--easy opens the menu without an initial command")
    interactive = args.interactive or not args.command
    call = None
    if args.command:
        try:
            call = _parse_call(args.command)
        except ValueError as error:
            parser.error(str(error))
        name, parameters = call
        if not interactive and (name == "start" or (name == "set" and parameters[0] == RUN_REQUEST)):
            parser.error(f"Use --interactive so the session stays open for a run request, or use stop to stop {args.motor}")

    extra = {"motor": args.motor} if args.motor != "M1" else {}
    session = (open_ram_motor(directory=args.ram_dir, port=args.port, restore_settings=interactive, **extra)
               if args.ram_dir else
               MotorController.connect(args.program, port=args.port, resume=args.resume,
                                       restore_settings=interactive, **extra))
    with session as motor:
        if call is not None:
            _display(_invoke(motor, *call))
        if interactive:
            console = run_easy_controls if args.easy else run_console
            console(motor)
