"""Motor access through DSS after verifying the target program."""

import logging
import math
from contextlib import contextmanager
from pathlib import Path
import struct
import time

from ._dss import DSSClient

LOGGER = logging.getLogger(__name__)
RUN_REQUEST = "flagEnableRunAndIdentify"
ENCODER_FEEDBACK_FAULT = 0x1000
MONITOR_TICK_SECONDS = 0.005
SUPPORTED_MOTORS = ("M1", "M2")
MOTOR_FIELDS_INFO = {
    "flagEnableRunAndIdentify": ("Uint16",  "WRITE 1 to run motor / 0 to stop"),
    "flagRunIdentAndOnLine":    ("Uint16",  "READ status: 1 = motor control active"),
    "flagEnableRestart":        ("Uint16",  "WRITE 1 to allow auto-restart after fault"),
    "flagEnableAlignment":      ("Uint16",  "WRITE 1 to run rotor alignment"),
    "flagEnableOffsetCalc":     ("Uint16",  "WRITE 1 to recalibrate current offsets"),
    "flagClearFaults":          ("Uint16",  "WRITE 1 to clear latched faults"),
    "enableSpeedCtrl":          ("Uint16",  "1 = speed loop enabled"),
    "enableCurrentCtrl":        ("Uint16",  "1 = current loop enabled"),
    "flagInitializeDone":       ("Uint16",  "READ status: 1 = controller initialized"),
    "faultMtrNow":              ("Uint16",  "READ fault bits right now (0 = no fault)"),
    "faultMtrUse":              ("Uint16",  "READ latched fault bits that stopped motor"),
    "motorState":               ("Int16",   "READ state machine enum"),
    "stopWaitTimeCnt":          ("Uint16",  "READ remaining restart delay in 5 ms ticks"),
    "operateMode":              ("Int16",   "READ control mode enum"),
    "ISRCount":                 ("Uint32",  "READ control interrupt counter"),
    "VdcBus_V":                 ("float32", "READ DC bus voltage in volts"),
    "I_A_phaseA":               ("float32", "READ phase A current in amps"),
    "I_A_phaseB":               ("float32", "READ phase B current in amps"),
    "I_A_phaseC":               ("float32", "READ phase C current in amps"),
    "Vabc_pu_phaseA":           ("float32", "READ phase A voltage command (pu)"),
    "Vabc_pu_phaseB":           ("float32", "READ phase B voltage command (pu)"),
    "Vabc_pu_phaseC":           ("float32", "READ phase C voltage command (pu)"),
    "cmpValue_phaseA":          ("Uint16",  "READ phase A PWM compare value"),
    "cmpValue_phaseB":          ("Uint16",  "READ phase B PWM compare value"),
    "cmpValue_phaseC":          ("Uint16",  "READ phase C PWM compare value"),
    "flagEnablePwm":            ("Uint16",  "READ PWM enable flag (do not force)"),
    "direction":                ("float32", "WRITE rotation direction (1.0 forward / -1.0 reverse)"),
    "speedRef_Hz":              ("float32", "WRITE target speed in Hz"),
    "speed_int_Hz":             ("float32", "READ ramped speed reference in Hz"),
    "speed_Hz":                 ("float32", "READ measured speed in Hz"),
    "speedStart_Hz":            ("float32", "WRITE speed threshold for startup"),
    "speedFilter_Hz":           ("float32", "READ filtered measured speed in Hz"),
    "encNow":                   ("Int32",   "READ current encoder count"),
    "angle_pu":                 ("float32", "READ rotor angle (per-unit)"),
    "accelerationMax_Hzps":     ("float32", "WRITE max acceleration in Hz/s"),
    "Is_A":                     ("float32", "READ total stator current magnitude (A)"),
    "Vs_V":                     ("float32", "READ applied stator voltage magnitude (V)"),
    "Id_set_A":                 ("float32", "WRITE d-axis current setpoint in amps"),
    "Iq_set_A":                 ("float32", "WRITE q-axis (torque) current setpoint in amps"),
    "IsRef_A":                  ("float32", "READ current reference from speed loop (A)"),
    "alignCurrent_A":           ("float32", "WRITE current used during alignment (A)"),
    "startCurrent_A":           ("float32", "WRITE current used during startup (A)"),
    "maxCurrent_A":             ("float32", "WRITE current limit in amps"),
    "torque_Nm":                ("float32", "READ estimated torque in Nm"),
}

MOTOR_FIELDS = {key: key for key in MOTOR_FIELDS_INFO}
MOTOR_FIELDS.update({
    "faultMtrNow": "faultMtrNow.all",
    "faultMtrUse": "faultMtrUse.all",
    "VdcBus_V": "senseData.VdcBus_V",
    "flagEnablePwm": "pwmData.flagEnablePwm",
    "Id_set_A": "Idq_set_A.value[0]",
    "Iq_set_A": "Idq_set_A.value[1]",
})
for index, phase in enumerate(("A", "B", "C")):
    MOTOR_FIELDS[f"I_A_phase{phase}"] = f"senseData.I_A.value[{index}]"
    MOTOR_FIELDS[f"Vabc_pu_phase{phase}"] = f"pwmData.Vabc_pu.value[{index}]"
    MOTOR_FIELDS[f"cmpValue_phase{phase}"] = f"pwmData.cmpValue[{index}]"

WRITABLE_KEYS = {
    key for key, (_, description) in MOTOR_FIELDS_INFO.items()
    if description.startswith("WRITE")
} | {"enableSpeedCtrl", "enableCurrentCtrl"}

FIELD_FORMATS = {"Uint16": "H", "Int16": "h", "Uint32": "I", "Int32": "i", "float32": "f"}
BOOLEAN_SETTINGS = {key for key in WRITABLE_KEYS if key.startswith(("flag", "enable"))}
ENCODER_STATUS_FIELDS = {
    "has_valid_sample": "encFirstCycle",
    "spi_framing_fault": "MT6826S_M1_Handle->spiFault",
    "feedback_lost_while_running": "MT6826S_M1_Handle->feedbackLost",
    "consecutive_rejected_frames": "MT6826S_M1_Handle->invalidFrames",
    "crc_errors": "MT6826S_M1_Handle->crcErrorCnt",
}
DIRECTION_SIGNS = {
    "cw": 1.0,
    "clockwise": 1.0,
    "ccw": -1.0,
    "counterclockwise": -1.0,
    "counter-clockwise": -1.0,
    "counter clockwise": -1.0,
}


def _command(client, name, **fields):
    response = client.execute(dict(name=name, **fields))
    if response.get("status") != "OK":
        raise RuntimeError(f"{name}: {response.get('message', response)}")
    return response


def _connect(client):
    client.open()
    response = client.execute({"name": "connect"})
    if response.get("status") != "OK" and "already connected" not in response.get("message", "").lower():
        raise RuntimeError(f"connect: {response.get('message', response)}")


def _encode(value, dtype):
    try:
        if dtype == "float32":
            value = float(value)
            if not math.isfinite(value):
                raise ValueError("Expected a finite value")
        elif isinstance(value, str):
            value = int(value, 0)
        return struct.pack("<" + FIELD_FORMATS[dtype], value)
    except (OverflowError, TypeError, struct.error) as error:
        raise ValueError(f"Invalid {dtype} value {value!r}") from error


def _normalize_motor(motor):
    name = str(motor).strip().upper()
    if name not in SUPPORTED_MOTORS:
        raise ValueError(f"Unsupported motor {motor!r}. Choose one of {', '.join(SUPPORTED_MOTORS)}.")
    return name


def _direction_sign(direction):
    """Convert a direction word or +/-1 value to the firmware sign."""
    if isinstance(direction, str):
        sign = DIRECTION_SIGNS.get(direction.strip().lower())
        if sign is not None:
            return sign
    try:
        sign = float(direction)
    except (TypeError, ValueError):
        sign = None
    if sign in (-1.0, 1.0):
        return sign
    choices = "cw/clockwise or ccw/counterclockwise (or +1/-1)"
    raise ValueError(f"Direction must be {choices}.")


class MotorController:
    """Access a CPU1 motor on a verified F28P65x DSS session. Use connect() or open_ram_motor()."""

    def __init__(self, client, program, *, motor="M1"):
        self._client = client
        self._run_requested = False
        self.motor = _normalize_motor(motor)
        _command(client, "verifyProgram", program=str(Path(program).resolve()))
        fields = self._resolve_fields(MOTOR_FIELDS)
        self._fields = {}
        self._startup_settings = {}
        for key, (dtype, description) in MOTOR_FIELDS_INFO.items():
            field = fields[key]
            if field["words"] * 2 != struct.calcsize(FIELD_FORMATS[dtype]):
                raise RuntimeError(f"Firmware type size differs for {key}")
            self._fields[key] = (field["address"], dtype, description)

    def _resolve_fields(self, fields):
        request = {"fields": fields}
        if self.motor != "M1":
            request["motor"] = self.motor
        response = _command(self._client, "resolveAddresses", **request)
        if self.motor != "M1" and response.get("motor") != self.motor:
            raise RuntimeError(
                f"Debug server did not confirm {self.motor} symbol resolution. "
                "Stop the server and run Boot RAM again."
            )
        return response["fields"]

    @classmethod
    @contextmanager
    def connect(cls, program, *, host="127.0.0.1", port=4444, resume=False, restore_settings=False, motor="M1"):
        """Open a control session for an already initialized CPU1 image."""
        client = DSSClient(host, port)
        try:
            _connect(client)
            controller = cls(client, program, motor=motor)
            with controller._session(restore_settings=restore_settings):
                if resume:
                    controller._run_requested = controller.get(RUN_REQUEST) != 0
                    _command(client, "runAsynch")
                yield controller
        finally:
            client.close()

    @contextmanager
    def _session(self, *, restore_settings=False):
        failed = False
        try:
            if self.get("flagInitializeDone") != 1:
                raise RuntimeError("Firmware is not initialized. Complete CPU1/CPU2 startup first.")
            if restore_settings:
                self._startup_settings = {
                    key: self._read_bytes(key) for key in self._fields
                    if key in WRITABLE_KEYS and key != RUN_REQUEST
                }
            yield self
        except BaseException:
            failed = True
            raise
        finally:
            try:
                if restore_settings:
                    self.reset()
                elif self._run_requested:
                    self.stop()
            except (OSError, RuntimeError) as error:
                LOGGER.error("Motor stop or settings restore failed: %s. Switch off motor supply power.", error)
                if not failed:
                    raise

    @property
    def fields(self):
        """Mapping of names to verified word address, type and description."""
        return self._fields.copy()

    def _field(self, name):
        try:
            return self._fields[name]
        except KeyError:
            raise ValueError(f"Unknown motor field {name!r}") from None

    def _read_bytes(self, name):
        address, dtype, _ = self._field(name)
        return self._read_memory(address, dtype)

    def _read_memory(self, address, dtype):
        byte_count = struct.calcsize(FIELD_FORMATS[dtype])
        reply = _command(self._client, "readData", page=0, address=address,
                         numValues=1, typeSize=8 * byte_count)
        return (int(reply["value"]) & ((1 << (8 * byte_count)) - 1)).to_bytes(byte_count, "little")

    def _write_bytes(self, name, value):
        address, _, _ = self._field(name)
        _command(self._client, "writeData", page=0, address=address,
                 value=int.from_bytes(value, "little"), typeSize=8 * len(value))

    def get(self, name):
        """Read a named firmware field in its native units."""
        _, dtype, _ = self._field(name)
        return struct.unpack("<" + FIELD_FORMATS[dtype], self._read_bytes(name))[0]

    def set(self, name, value):
        """Write a supported setting. Status and position fields are read-only."""
        _, dtype, _ = self._field(name)
        if name not in WRITABLE_KEYS:
            raise ValueError(f"{name} is read-only")
        if name == "direction":
            value = _direction_sign(value)
        encoded = _encode(value, dtype)
        if name in BOOLEAN_SETTINGS and int.from_bytes(encoded, "little") not in (0, 1):
            raise ValueError(f"{name} accepts 0 or 1")
        if name == "maxCurrent_A" and struct.unpack("<f", encoded)[0] <= 0:
            raise ValueError("Current limit must be positive")
        if name == RUN_REQUEST:
            if encoded == b"\x01\x00":
                self.start()
            else:
                self.stop()
        else:
            self._write_bytes(name, encoded)

    def get_position(self, unit="turns"):
        """Read encoder-relative motor shaft position or raw wrapping encoder counts."""
        if unit == "counts":
            return self.get("encNow")
        scale = {"turns": 1.0, "degrees": 360.0, "radians": math.tau}.get(unit)
        if scale is None:
            raise ValueError("Position unit must be turns, degrees, radians, or counts")
        return self.get("angle_pu") * scale

    def get_velocity(self):
        """Read measured velocity in electrical Hz."""
        return self.get("speed_Hz")

    def get_velocity_target(self):
        """Read the requested velocity in electrical Hz."""
        return self.get("speedRef_Hz")

    def set_direction(self, direction):
        """Set firmware rotation sign: ``cw`` maps to +1 and ``ccw`` to -1.

        The physical shaft direction depends on the motor wiring and should be
        confirmed for the connected assembly.
        """
        self.set("direction", direction)

    def set_velocity(self, hz, direction=None):
        """Set electrical speed in Hz, optionally choosing ``cw`` or ``ccw``.

        Without ``direction``, the existing signed-Hz behavior is preserved.
        With it, ``abs(hz)`` is signed using the requested direction.
        """
        if direction is not None:
            try:
                magnitude = abs(float(hz))
            except (TypeError, ValueError) as error:
                raise ValueError("Speed must be a finite number") from error
            self.set("speedRef_Hz", magnitude * _direction_sign(direction))
            return
        self.set("speedRef_Hz", hz)

    def get_current(self):
        """Read total measured stator current in amps."""
        return self.get("Is_A")

    def get_current_limit(self):
        """Read the configured current limit in amps."""
        return self.get("maxCurrent_A")

    def set_current_limit(self, amps):
        """Set the current limit in amps for the connected motor profile."""
        self.set("maxCurrent_A", amps)

    def get_status(self):
        """Read run state, faults, bus voltage, and the interrupt count."""
        keys = ("flagInitializeDone", RUN_REQUEST, "flagRunIdentAndOnLine",
                "faultMtrNow", "faultMtrUse", "VdcBus_V", "ISRCount")
        return {key: self.get(key) for key in keys}

    def get_encoder_status(self):
        """Read MT6826S fault flags and counters from an initialized RAM build."""
        fields = self._resolve_fields(ENCODER_STATUS_FIELDS)
        values = {}
        for key in ENCODER_STATUS_FIELDS:
            field = fields[key]
            if field["words"] != 1:
                raise RuntimeError(f"Firmware type size differs for encoder field {key}")
            values[key] = int.from_bytes(self._read_memory(field["address"], "Uint16"), "little")
        return values

    def start(self):
        """Request motion using the current velocity reference."""
        self._check_start_ready()
        self._request_run(True)

    def _check_start_ready(self):
        if self.get("flagInitializeDone") != 1:
            raise RuntimeError("Motor controller is not initialized")
        faults = (self.get("faultMtrNow"), self.get("faultMtrUse"))
        if (faults[0] | faults[1]) & ENCODER_FEEDBACK_FAULT:
            raise ValueError("Cannot start with an encoder feedback fault (0x1000)")
        if any(faults):
            raise ValueError(f"Cannot start with current/active faults {faults}")
        wait_ticks = self.get("stopWaitTimeCnt")
        if wait_ticks:
            raise ValueError(f"Restart delay has about {wait_ticks * MONITOR_TICK_SECONDS:.1f} s left. "
                             "Try Start again after the delay.")

    def _request_run(self, enabled):
        if enabled:
            # A failed write can still have reached the target.
            self._run_requested = True
        self._write_bytes(RUN_REQUEST, _encode(int(enabled), "Uint16"))

    def stop(self):
        """Clear the run request and wait briefly for the controller to go inactive."""
        self._request_run(False)
        self._wait_stopped()

    def _wait_stopped(self):
        deadline = time.monotonic() + 1.0
        while self.get("flagRunIdentAndOnLine"):
            if time.monotonic() >= deadline:
                raise RuntimeError(f"{self.motor} still reports active after the stop request. Switch off motor supply power.")
            time.sleep(0.02)
        self._run_requested = False

    def oscillate(self, rotations=3.0, cycles=1, speed_hz=5.0):
        """Move back and forth by ``rotations`` turns for ``cycles`` round trips (0 = until Ctrl+C)."""
        from .oscillate import oscillate_rotations

        try:
            rotations_val = float(rotations)
            cycles_val = int(cycles)
            speed_val = float(speed_hz)
        except (TypeError, ValueError) as error:
            raise ValueError("Usage: oscillate [ROTATIONS] [CYCLES] [SPEED_HZ]") from error
        if not math.isfinite(rotations_val) or not math.isfinite(speed_val):
            raise ValueError("Rotations and speed must be finite numbers")

        def log_event(name, info):
            if name == "turnaround":
                print(f"  turnaround cycle {info['cycle']} ({info['turns']:.2f} turns)", flush=True)
            elif name == "cycle_done":
                print(f"  cycle {info['cycle']} complete ({info['turns']:.2f} turns)", flush=True)

        try:
            wait_ticks = self.get("stopWaitTimeCnt")
            if wait_ticks:
                print(f"Waiting {wait_ticks * MONITOR_TICK_SECONDS:.1f} s for restart delay...", flush=True)
                deadline = time.monotonic() + wait_ticks * MONITOR_TICK_SECONDS + 2.0
                while self.get("stopWaitTimeCnt"):
                    if time.monotonic() >= deadline:
                        raise RuntimeError("Restart delay did not clear in time")
                    time.sleep(0.1)
            return oscillate_rotations(
                self,
                rotations=rotations_val,
                cycles=cycles_val,
                speed_hz=speed_val,
                on_event=log_event,
            )
        except KeyboardInterrupt:
            print(f"\n{self.motor} oscillation stopped by user.", flush=True)
            return None

    def reset(self, name=None):
        """Restore settings captured by a session opened with restore_settings=True."""
        if name == RUN_REQUEST:
            self.stop()
        elif name is None:
            self.stop()
            for field, value in self._startup_settings.items():
                self._write_bytes(field, value)
        elif name in self._startup_settings:
            self._write_bytes(name, self._startup_settings[name])
        else:
            raise ValueError(f"No writable startup setting for {name!r}")
