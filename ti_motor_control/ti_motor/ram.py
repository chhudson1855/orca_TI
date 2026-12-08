"""Boot and operate the prepared dual-core RAM images."""

import argparse
from contextlib import ExitStack, contextmanager
import hashlib
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import time

from ._broker import read_broker_info
from ._dss import DSSClient
from ._ram_images import ENTRY, OUT, check_pair
from .controller import (
    ENCODER_FEEDBACK_FAULT,
    SUPPORTED_MOTORS,
    MotorController,
    _command,
    _connect,
    format_encoder_fault,
)

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SETTINGS = {
    "CcsRoot": r"C:\ti\ccs1281\ccs",
    "Port": 4444,
}


def load_settings(path=ROOT / "settings.json"):
    """Read local CCS and port defaults from settings.json when available."""
    settings = dict(DEFAULT_SETTINGS)
    if Path(path).is_file():
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        if data.get("CcsRoot"):
            settings["CcsRoot"] = str(data["CcsRoot"])
        if data.get("Port") is not None:
            settings["Port"] = int(data["Port"])
    return settings


def persistent_runtime_directory(port, *, prefix="orca-ti-dss-"):
    """Return a deterministic temp directory so Eclipse OSGi state and server.pid persist per port."""
    identity = f"{str(ROOT).lower()}|{int(port)}".encode("utf-8")
    digest = hashlib.sha256(identity).hexdigest()[:12]
    return Path(tempfile.gettempdir()) / f"{prefix}{digest}"


def _server_command(runtime):
    return [
        "powershell.exe",
        "-NoProfile",
        "-ExecutionPolicy",
        "Bypass",
        "-File",
        str(ROOT / "scripts/superomegatests/start_ti_server.ps1"),
        "-RuntimeDirectory",
        str(runtime),
    ]


def start_dss_server(*, ccs_root, port, runtime=None):
    """Launch the standalone TI DSS server in a deterministic runtime directory."""
    runtime_dir = persistent_runtime_directory(port) if runtime is None else Path(runtime)
    runtime_dir.mkdir(parents=True, exist_ok=True)
    print(f"Debug logs: {runtime_dir}", flush=True)
    subprocess.run([*_server_command(runtime_dir), "-CcsRoot", ccs_root, "-Port", str(port)], check=True)
    return runtime_dir


def start_broker(*, port, runtime):
    """Launch the background session broker that keeps DSS sockets open between runs."""
    runtime_dir = Path(runtime)
    runtime_dir.mkdir(parents=True, exist_ok=True)
    (runtime_dir / "broker.json").unlink(missing_ok=True)
    flags = (
        getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
        | getattr(subprocess, "DETACHED_PROCESS", 0)
        | getattr(subprocess, "CREATE_NO_WINDOW", 0)
    )
    with (runtime_dir / "broker.log").open("w", encoding="utf-8") as log_file:
        proc = subprocess.Popen(
            [
                sys.executable,
                "-c",
                "from ti_motor._broker import main; raise SystemExit(main())",
                "--port",
                str(port),
                "--runtime",
                str(runtime_dir),
            ],
            cwd=str(ROOT),
            stdin=subprocess.DEVNULL,
            stdout=log_file,
            stderr=subprocess.STDOUT,
            close_fds=True,
            creationflags=flags,
        )
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        info = read_broker_info(runtime_dir)
        if info is not None:
            return info
        if proc.poll() is not None:
            raise RuntimeError(f"Session broker exited early (code {proc.returncode}); see {runtime_dir / 'broker.log'}")
        time.sleep(0.05)
    proc.terminate()
    raise RuntimeError(f"Timed out waiting for session broker; see {runtime_dir / 'broker.log'}")


def stop_broker(*, port=4444, runtime=None):
    """Shut down an active session broker so TestServer cleanly halts the cores."""
    runtime_dir = persistent_runtime_directory(port) if runtime is None else Path(runtime)
    info = read_broker_info(runtime_dir)
    if info is None:
        return False
    client = DSSClient("127.0.0.1", int(info["cpu1_port"]), timeout=5)
    try:
        client.open()
        client.execute({"name": "__shutdown__"})
    except OSError:
        pass
    finally:
        client.close()
    deadline = time.monotonic() + 3.0
    while (runtime_dir / "broker.json").exists() and time.monotonic() < deadline:
        time.sleep(0.05)
    (runtime_dir / "broker.json").unlink(missing_ok=True)
    return True


def stop_dss_server(*, port=4444, runtime=None):
    """Stop any standalone TI DSS server (and session broker) associated with ``port`` or ``runtime``."""
    target = persistent_runtime_directory(port) if runtime is None else Path(runtime)
    had_broker = stop_broker(port=port, runtime=target)
    (target / "active_dir.txt").unlink(missing_ok=True)
    had_pid = (target / "server.pid").is_file()
    result = subprocess.run([*_server_command(target), "-Stop"], check=False)
    if result.returncode != 0:
        raise RuntimeError(f"Failed to stop TI debug server (exit code {result.returncode})")
    if not had_pid and not had_broker:
        print(f"No persistent TI server found for port {port}.", flush=True)
    return target


@contextmanager
def managed_dss_server(*, prefix, ccs_root, port, runtime=None):
    """Launch the standalone TI DSS server, stopping it on exit (preserving non-ephemeral workspaces)."""
    ephemeral = runtime is None
    runtime_dir = Path(tempfile.mkdtemp(prefix=prefix)) if ephemeral else Path(runtime)
    runtime_dir.mkdir(parents=True, exist_ok=True)
    server = _server_command(runtime_dir)
    print(f"Debug logs: {runtime_dir}", flush=True)
    body_failed = False
    try:
        subprocess.run([*server, "-CcsRoot", ccs_root, "-Port", str(port)], check=True)
        yield runtime_dir
    except BaseException:
        body_failed = True
        raise
    finally:
        stop_result = subprocess.run([*server, "-Stop"], check=False)
        if ephemeral and not body_failed:
            shutil.rmtree(runtime_dir, ignore_errors=True)
        if stop_result.returncode != 0 and not body_failed:
            raise RuntimeError(f"Failed to stop TI debug server (exit code {stop_result.returncode})")


def _connect_existing(stack, port):
    client = DSSClient("127.0.0.1", port, timeout=70)
    stack.callback(client.close)
    _connect(client)
    return client


def _connect_halted(stack, port):
    client = _connect_existing(stack, port)
    if not _command(client, "inspect")["halted"]:
        raise RuntimeError("Expected an idle, halted core before staging or continuing")
    return client


def initialized_chunks(data, chunk_bytes=4096):
    phoff, = struct.unpack_from("<I", data, 28)
    phsize, phnum = struct.unpack_from("<HH", data, 42)
    for i in range(phnum):
        kind, offset, _, address, size, *_ = struct.unpack_from("<8I", data, phoff + i * phsize)
        if kind != 1:
            continue
        for pos in range(0, size, chunk_bytes):
            part = data[offset + pos:offset + min(size, pos + chunk_bytes)]
            words = [str(word) for (word,) in struct.iter_unpack("<H", part)]
            yield address + pos // 2, ",".join(words)


def upload(client, core, image):
    path, data = image
    for address, values in initialized_chunks(data):
        _command(client, "writeDataArray", page=0, address=address, typeSize=16, values=values)
    # TI's ordinary program-load hook resets the target. Writing only checked RAM
    # segments allows CPU1 to retain ownership configuration during the CPU2 upload.
    return _command(client, "prepareRamEntry", program=str(Path(path).resolve()), entry=ENTRY[core], gate=core == "cpu1")


def stage(cpu1, cpu2, images):
    gate = upload(cpu1, "cpu1", images["cpu1"])["gateAddress"]
    _command(cpu1, "writeData", page=0, address=gate, typeSize=16, value=0)
    _command(cpu1, "runAsynch")
    time.sleep(0.3)
    _command(cpu1, "halt")
    if _command(cpu1, "ramStartupState", core="cpu1")["stage"] != 1:
        raise RuntimeError("CPU1 did not reach the RAM ownership gate; CPU2 upload skipped")
    upload(cpu2, "cpu2", images["cpu2"])
    if _command(cpu1, "ramStartupState", core="cpu1")["stage"] != 1:
        raise RuntimeError("CPU1 staging gate changed during CPU2 upload")
    print("Both RAM images verified on target. Both cores halted before drive initialization.")


def _clear_recoverable_faults(controller):
    """Clear latched recoverable faults (including feedbackLost when spiFault is 0)."""
    faults = int(controller.get("faultMtrNow")) | int(controller.get("faultMtrUse"))
    if not faults:
        return
    if faults & ENCODER_FEEDBACK_FAULT:
        enc = controller.get_encoder_status()
        if enc["spi_framing_fault"]:
            raise RuntimeError(
                f"{controller.motor} has a SPI framing fault (spi_framing_fault=1); "
                "run --stop-server and power-cycle the board."
            )
    controller.set("flagClearFaults", 1)
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:
        if not (controller.get("faultMtrNow") | controller.get("faultMtrUse")):
            print(f"Cleared {controller.motor} latched faults (0x{faults:04X}).", flush=True)
            return
        time.sleep(0.02)


def _normalize_motors(motor="M1", motors=None):
    if motors is None:
        return (motor,)
    names = tuple(dict.fromkeys(str(m).strip().upper() for m in motors))
    if not names:
        raise ValueError("At least one motor must be selected")
    return names


def _resolve_controllers(cpu1, program, motors, *, verify=True):
    return [
        MotorController(cpu1, program, motor=name, verify=(verify and index == 0))
        for index, name in enumerate(motors)
    ]


def _verify_idle_and_isr(controllers, cpu2, *, max_current_limit=0.30001, isr_wait=0.15, clear_faults=False):
    items = list(controllers) if isinstance(controllers, (list, tuple)) else [controllers]
    other = _command(cpu2, "ramStartupState", core="cpu2")
    first = items[0].get("ISRCount")
    time.sleep(isr_wait)
    second = items[0].get("ISRCount")
    if first == second or other["isr"] == _command(cpu2, "ramStartupState", core="cpu2")["isr"]:
        raise RuntimeError("Expected interrupt counters to advance on both cores")
    for controller in items:
        if clear_faults:
            _clear_recoverable_faults(controller)
        values = {key: controller.get(key) for key in
                  ("flagEnableRunAndIdentify", "faultMtrNow", "faultMtrUse", "VdcBus_V", "maxCurrent_A")}
        print(f"{controller.motor} ISR {first} -> {second}. Idle readings: {values}", flush=True)
        if any(values[key] != 0 for key in ("flagEnableRunAndIdentify", "faultMtrNow", "faultMtrUse")):
            fault_bits = int(values["faultMtrNow"]) | int(values["faultMtrUse"])
            detail = format_encoder_fault(controller) if (fault_bits & ENCODER_FEEDBACK_FAULT) else ""
            raise RuntimeError(f"{controller.motor} must be stopped and fault-free before control{detail}")
        if max_current_limit is not None and not (0 < values["maxCurrent_A"] <= max_current_limit):
            raise RuntimeError(f"{controller.motor} current limit is outside the prepared profile")


def _initialize(cpu1, cpu2, images, *, motor="M1", motors=None, max_current_limit=0.30001, skip_verify=False):
    # Recheck identity and state on continuation; a reset or power cycle invalidates staging.
    selected = _normalize_motors(motor, motors)
    controllers = _resolve_controllers(cpu1, images["cpu1"][0], selected, verify=not skip_verify)
    if not skip_verify:
        _command(cpu2, "verifyProgram", program=str(Path(images["cpu2"][0]).resolve()))
    state = _command(cpu1, "ramStartupState", core="cpu1")
    pc1 = _command(cpu1, "inspect")["pc"]
    pc2 = _command(cpu2, "inspect")["pc"]
    if state["stage"] != 1 or not 0xA002 <= pc1 < 0x10000 or pc2 != ENTRY["cpu2"]:
        raise RuntimeError("Expected the staged CPU1 wait loop and CPU2 RAM entry")
    _command(cpu1, "writeData", page=0, address=state["address"], typeSize=16, value=2)
    _command(cpu1, "runAsynch")
    deadline = time.monotonic() + 15
    while _command(cpu1, "ramStartupState", core="cpu1")["stage"] != 3:
        if time.monotonic() >= deadline:
            raise RuntimeError("CPU1 did not finish board setup and issue RAM boot")
        time.sleep(0.15)
    cpu2_state = _command(cpu2, "inspect", haltedPcOnly=True)
    if cpu2_state["halted"]:
        if cpu2_state["pc"] != ENTRY["cpu2"]:
            raise RuntimeError("CPU2 stopped away from the verified RAM entry after boot")
        _command(cpu2, "runAsynch")
    deadline = time.monotonic() + 90
    while True:
        other = _command(cpu2, "ramStartupState", core="cpu2")
        if other["initialized"] == 1 and all(ctrl.get("flagInitializeDone") == 1 for ctrl in controllers):
            break
        if time.monotonic() >= deadline:
            raise RuntimeError("Both cores did not finish offset calibration and initialization")
        time.sleep(0.25)
    _verify_idle_and_isr(controllers, cpu2, max_current_limit=max_current_limit, isr_wait=0.15)
    return controllers[0] if motors is None else controllers


def _record_active_directory(runtime_dir, directory):
    (Path(runtime_dir) / "active_dir.txt").write_text(str(Path(directory).resolve()), encoding="utf-8")


def _active_directory_matches(runtime_dir, directory):
    marker = Path(runtime_dir) / "active_dir.txt"
    if not marker.is_file():
        return False
    return marker.read_text(encoding="utf-8").strip() == str(Path(directory).resolve())


def _resume_or_restage(cpu1, cpu2, images, *, motor="M1", motors=None, max_current_limit=0.30001,
                       through_broker=False, directory=None, runtime_dir=None, clear_faults=False):
    """Attach to an already-initialized dual-core RAM session, or re-stage if reset/changed."""
    info1 = _command(cpu1, "inspect")
    info2 = _command(cpu2, "inspect")
    if not info1["connected"] or not info2["connected"]:
        try:
            if not info1["connected"]:
                _command(cpu1, "connect", force=True)
            if not info2["connected"]:
                _command(cpu2, "connect", force=True)
            info1 = _command(cpu1, "inspect")
            info2 = _command(cpu2, "inspect")
        except RuntimeError as error:
            raise RuntimeError(
                f"Target JTAG connection was lost ({error}). "
                "Switch off motor supply power, run --stop-server, power-cycle the board and XDS110, and retry."
            ) from error
        if not info1["connected"] or not info2["connected"]:
            raise RuntimeError(
                "Target JTAG connection was lost. "
                "Switch off motor supply power, run --stop-server, power-cycle the board and XDS110, and retry."
            )
    dir_matches = True if (runtime_dir is None or directory is None) else _active_directory_matches(runtime_dir, directory)
    selected = _normalize_motors(motor, motors)

    controllers = None
    other = {"initialized": 0}
    init1 = False
    if dir_matches:
        try:
            # Through the broker, both cores keep running in idle, so skip verifyProgram against mutable .data.
            controllers = _resolve_controllers(cpu1, images["cpu1"][0], selected, verify=not through_broker)
            if not through_broker:
                _command(cpu2, "verifyProgram", program=str(Path(images["cpu2"][0]).resolve()))
            other = _command(cpu2, "ramStartupState", core="cpu2")
            init1 = all(ctrl.get("flagInitializeDone") == 1 for ctrl in controllers)
        except RuntimeError:
            controllers = None

    if controllers is not None and other["initialized"] == 1 and init1:
        if info2["halted"]:
            _command(cpu2, "runAsynch")
        if info1["halted"]:
            _command(cpu1, "runAsynch")
        _verify_idle_and_isr(controllers, cpu2, max_current_limit=max_current_limit,
                             isr_wait=0.1, clear_faults=clear_faults)
        print("Reattached to initialized RAM session.", flush=True)
        return controllers[0] if motors is None else controllers

    if not info1["halted"]:
        _command(cpu1, "halt")
    if not info2["halted"]:
        _command(cpu2, "halt")
    init_kwargs = {"motors": selected} if motors is not None else {"motor": motor}
    if dir_matches:
        try:
            result = _initialize(cpu1, cpu2, images, max_current_limit=max_current_limit,
                                 skip_verify=True, **init_kwargs)
        except RuntimeError:
            stage(cpu1, cpu2, images)
            result = _initialize(cpu1, cpu2, images, max_current_limit=max_current_limit,
                                 skip_verify=True, **init_kwargs)
    else:
        stage(cpu1, cpu2, images)
        result = _initialize(cpu1, cpu2, images, max_current_limit=max_current_limit,
                             skip_verify=True, **init_kwargs)
    if runtime_dir is not None and directory is not None:
        _record_active_directory(runtime_dir, directory)
    return result


@contextmanager
def _enter_sessions(controllers, *, restore_settings=False):
    with ExitStack() as session_stack:
        for controller in controllers:
            session_stack.enter_context(controller._session(restore_settings=restore_settings))
        yield controllers


@contextmanager
def open_ram_motors(*, directory=OUT, port=4444, restore_settings=False, motors=("M1", "M2"), max_current_limit=0.30001):
    """Initialize a staged session for one or more CPU1 motors and hold connections until exit."""
    selected = _normalize_motors(motors=motors)
    images = check_pair(directory)
    with ExitStack() as stack:
        cpu1 = _connect_halted(stack, port)
        cpu2 = _connect_halted(stack, port + 1)
        controllers = _initialize(cpu1, cpu2, images, motors=selected, max_current_limit=max_current_limit)
        with _enter_sessions(controllers, restore_settings=restore_settings):
            yield controllers


@contextmanager
def open_ram_motor(*, directory=OUT, port=4444, restore_settings=False, motor="M1", max_current_limit=0.30001):
    """Initialize a staged session and hold both core connections until exit."""
    images = check_pair(directory)
    with ExitStack() as stack:
        cpu1 = _connect_halted(stack, port)
        cpu2 = _connect_halted(stack, port + 1)
        controller = _initialize(cpu1, cpu2, images, motor=motor, max_current_limit=max_current_limit)
        with controller._session(restore_settings=restore_settings):
            yield controller


@contextmanager
def open_or_boot_ram_motors(
    *,
    directory=OUT,
    port=4444,
    ccs_root=DEFAULT_SETTINGS["CcsRoot"],
    restore_settings=False,
    motors=("M1", "M2"),
    max_current_limit=0.30001,
    keep_server=False,
    clear_faults=False,
):
    """Reuse an active session broker / DSS server or boot one once for multiple CPU1 motors."""
    selected = _normalize_motors(motors=motors)
    images = check_pair(directory)
    runtime_dir = persistent_runtime_directory(port)
    with ExitStack() as stack:
        broker = read_broker_info(runtime_dir)
        if broker is not None:
            cpu1 = _connect_existing(stack, int(broker["cpu1_port"]))
            cpu2 = _connect_existing(stack, int(broker["cpu2_port"]))
            controllers = _resume_or_restage(
                cpu1, cpu2, images, motors=selected, max_current_limit=max_current_limit,
                through_broker=True, directory=directory, runtime_dir=runtime_dir,
                clear_faults=clear_faults,
            )
            with _enter_sessions(controllers, restore_settings=restore_settings):
                yield controllers
            return

        try:
            cpu1 = _connect_existing(stack, port)
            cpu2 = _connect_existing(stack, port + 1)
        except OSError:
            stack.close()
            if keep_server:
                start_dss_server(ccs_root=ccs_root, port=port, runtime=runtime_dir)
                try:
                    broker = start_broker(port=port, runtime=runtime_dir)
                    cpu1 = _connect_halted(stack, int(broker["cpu1_port"]))
                    cpu2 = _connect_halted(stack, int(broker["cpu2_port"]))
                    stage(cpu1, cpu2, images)
                    controllers = _initialize(cpu1, cpu2, images, motors=selected,
                                              max_current_limit=max_current_limit, skip_verify=True)
                    _record_active_directory(runtime_dir, directory)
                except BaseException:
                    stack.close()
                    stop_dss_server(port=port, runtime=runtime_dir)
                    raise
                print(
                    f"Persistent TI server kept running on ports {port}/{port + 1}. "
                    "Use --stop-server when finished.",
                    flush=True,
                )
            else:
                stack.enter_context(
                    managed_dss_server(
                        prefix="orca-ti-dss-",
                        ccs_root=ccs_root,
                        port=port,
                        runtime=runtime_dir,
                    )
                )
                cpu1 = _connect_halted(stack, port)
                cpu2 = _connect_halted(stack, port + 1)
                stage(cpu1, cpu2, images)
                controllers = _initialize(cpu1, cpu2, images, motors=selected,
                                          max_current_limit=max_current_limit, skip_verify=True)
        else:
            controllers = _resume_or_restage(
                cpu1, cpu2, images, motors=selected, max_current_limit=max_current_limit,
                through_broker=False, directory=directory, runtime_dir=runtime_dir,
                clear_faults=clear_faults,
            )
        with _enter_sessions(controllers, restore_settings=restore_settings):
            yield controllers


@contextmanager
def open_or_boot_ram_motor(
    *,
    directory=OUT,
    port=4444,
    ccs_root=DEFAULT_SETTINGS["CcsRoot"],
    restore_settings=False,
    motor="M1",
    max_current_limit=0.30001,
    keep_server=False,
    clear_faults=False,
):
    """Reuse an active session broker / DSS server or boot one once."""
    images = check_pair(directory)
    runtime_dir = persistent_runtime_directory(port)
    with ExitStack() as stack:
        broker = read_broker_info(runtime_dir)
        if broker is not None:
            cpu1 = _connect_existing(stack, int(broker["cpu1_port"]))
            cpu2 = _connect_existing(stack, int(broker["cpu2_port"]))
            controller = _resume_or_restage(
                cpu1, cpu2, images, motor=motor, max_current_limit=max_current_limit,
                through_broker=True, directory=directory, runtime_dir=runtime_dir,
                clear_faults=clear_faults,
            )
            with controller._session(restore_settings=restore_settings):
                yield controller
            return

        try:
            cpu1 = _connect_existing(stack, port)
            cpu2 = _connect_existing(stack, port + 1)
        except OSError:
            stack.close()
            if keep_server:
                start_dss_server(ccs_root=ccs_root, port=port, runtime=runtime_dir)
                try:
                    broker = start_broker(port=port, runtime=runtime_dir)
                    cpu1 = _connect_halted(stack, int(broker["cpu1_port"]))
                    cpu2 = _connect_halted(stack, int(broker["cpu2_port"]))
                    stage(cpu1, cpu2, images)
                    controller = _initialize(cpu1, cpu2, images, motor=motor,
                                             max_current_limit=max_current_limit, skip_verify=True)
                    _record_active_directory(runtime_dir, directory)
                except BaseException:
                    stack.close()
                    stop_dss_server(port=port, runtime=runtime_dir)
                    raise
                print(
                    f"Persistent TI server kept running on ports {port}/{port + 1}. "
                    "Use --stop-server when finished.",
                    flush=True,
                )
            else:
                stack.enter_context(
                    managed_dss_server(
                        prefix="orca-ti-dss-",
                        ccs_root=ccs_root,
                        port=port,
                        runtime=runtime_dir,
                    )
                )
                cpu1 = _connect_halted(stack, port)
                cpu2 = _connect_halted(stack, port + 1)
                stage(cpu1, cpu2, images)
                controller = _initialize(cpu1, cpu2, images, motor=motor,
                                         max_current_limit=max_current_limit, skip_verify=True)
        else:
            controller = _resume_or_restage(
                cpu1, cpu2, images, motor=motor, max_current_limit=max_current_limit,
                through_broker=False, directory=directory, runtime_dir=runtime_dir,
                clear_faults=clear_faults,
            )
        with controller._session(restore_settings=restore_settings):
            yield controller


def main():
    from .cli import run_console, run_easy_controls

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["stage", "controls", "easy"])
    parser.add_argument("--port", type=int, default=4444)
    parser.add_argument("--directory", default=OUT)
    parser.add_argument("--motor", type=str.upper, choices=SUPPORTED_MOTORS, default="M1")
    args = parser.parse_args()
    if args.action != "stage":
        console = run_easy_controls if args.action == "easy" else run_console
        with open_ram_motor(directory=args.directory, port=args.port,
                            restore_settings=True, motor=args.motor) as motor:
            console(motor)
    else:
        images = check_pair(args.directory)
        with ExitStack() as stack:
            cpu1 = _connect_halted(stack, args.port)
            cpu2 = _connect_halted(stack, args.port + 1)
            stage(cpu1, cpu2, images)
