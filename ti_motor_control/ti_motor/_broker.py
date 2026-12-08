"""Hold open local DSS TestServer sockets across runs so CPU1/CPU2 stay running in idle."""

import argparse
import json
import os
from pathlib import Path
import socket
import socketserver
import threading
import time

from ._dss import DSSClient


class _CoreBridge:
    """Thread-safe bridge holding one persistent DSSClient connection."""

    def __init__(self, dss_port):
        self.client = DSSClient("127.0.0.1", dss_port, timeout=70)
        self.client.open()
        self.lock = threading.Lock()
        self.connected = False

    def close(self):
        with self.lock:
            self.client.close()

    def execute(self, command):
        with self.lock:
            name = command.get("name")
            if name == "connect" and self.connected and not command.get("force"):
                return {"status": "OK"}
            upstream = {k: v for k, v in command.items() if k != "force"}
            reply = self.client.execute(upstream)
            msg = str(reply.get("message", "")).lower()
            if name == "connect":
                if reply.get("status") == "OK" or "already connected" in msg:
                    self.connected = True
                else:
                    self.connected = False
            elif reply.get("status") != "OK" and any(
                token in msg for token in ("not connected", "0x200000", "-1135", "-1044", "-2131")
            ):
                self.connected = False
            return reply


class _ProxyServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, bridge, on_shutdown):
        self.bridge = bridge
        self.on_shutdown = on_shutdown
        super().__init__(("127.0.0.1", 0), _ProxyHandler)


class _ProxyHandler(socketserver.StreamRequestHandler):
    def handle(self):
        while True:
            raw = self.rfile.readline()
            if not raw:
                return
            try:
                command = json.loads(raw)
            except ValueError:
                reply = {"status": "FAIL", "message": "Invalid JSON command"}
                self.wfile.write((json.dumps(reply) + "\n").encode("utf-8"))
                self.wfile.flush()
                continue

            if command.get("name") == "__shutdown__":
                self.wfile.write((json.dumps({"status": "OK"}) + "\n").encode("utf-8"))
                self.wfile.flush()
                self.server.on_shutdown()
                return

            try:
                reply = self.server.bridge.execute(command)
            except (OSError, ConnectionError) as error:
                reply = {"status": "FAIL", "message": str(error)}
                self.wfile.write((json.dumps(reply) + "\n").encode("utf-8"))
                self.wfile.flush()
                self.server.on_shutdown()
                return

            self.wfile.write((json.dumps(reply) + "\n").encode("utf-8"))
            self.wfile.flush()


def run_broker(*, dss_port, runtime_dir):
    runtime = Path(runtime_dir)
    runtime.mkdir(parents=True, exist_ok=True)
    info_path = runtime / "broker.json"
    stop_event = threading.Event()

    cpu1_bridge = _CoreBridge(dss_port)
    try:
        cpu2_bridge = _CoreBridge(dss_port + 1)
    except BaseException:
        cpu1_bridge.close()
        raise

    servers = []
    try:
        s1 = _ProxyServer(cpu1_bridge, stop_event.set)
        s2 = _ProxyServer(cpu2_bridge, stop_event.set)
        servers.extend((s1, s2))
        for server in servers:
            threading.Thread(target=server.serve_forever, daemon=True).start()

        info = {
            "pid": os.getpid(),
            "host": "127.0.0.1",
            "dss_port": dss_port,
            "cpu1_port": s1.server_address[1],
            "cpu2_port": s2.server_address[1],
        }
        info_path.write_text(json.dumps(info, indent=2), encoding="utf-8")
        stop_event.wait()
    finally:
        info_path.unlink(missing_ok=True)
        for server in servers:
            server.shutdown()
            server.server_close()
        cpu1_bridge.close()
        cpu2_bridge.close()


def read_broker_info(runtime_dir):
    """Return active broker connection info if broker.json exists and its ports accept TCP."""
    info_path = Path(runtime_dir) / "broker.json"
    if not info_path.is_file():
        return None
    try:
        info = json.loads(info_path.read_text(encoding="utf-8"))
        for key in ("cpu1_port", "cpu2_port"):
            with socket.create_connection(("127.0.0.1", int(info[key])), timeout=0.5):
                pass
        return info
    except (OSError, ValueError, KeyError, TypeError):
        info_path.unlink(missing_ok=True)
        return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--runtime", type=Path, required=True)
    args = parser.parse_args(argv)
    run_broker(dss_port=args.port, runtime_dir=args.runtime)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
