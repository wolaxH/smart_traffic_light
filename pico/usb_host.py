"""Laptop-only bridge for the Pico's MicroPython USB CDC console."""
import asyncio
import json
import secrets
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None


def candidates():
    if serial is None:
        return []
    return [p.device for p in list_ports.comports() if p.vid == 0x2E8A]


def exchange(port, route, body):
    # A unique ID rejects late replies and console output after a reconnect.
    seq = secrets.token_hex(6)
    payload = json.dumps([seq, route, body], separators=(",", ":")).encode("ascii")
    if len(payload) > 8192:
        return 400, {"error": "USB message exceeds 8192 bytes"}
    port.write(payload + b"\n")
    deadline = time.monotonic() + 0.9
    buf = bytearray()
    while time.monotonic() < deadline:
        buf.extend(port.read(max(1, min(port.in_waiting, 4096))))
        while b"\n" in buf:
            raw, _, buf = buf.partition(b"\n")
            try:
                reply = json.loads(raw)
            except (ValueError, UnicodeError):
                continue
            if (isinstance(reply, list) and len(reply) == 3 and reply[0] == seq
                    and isinstance(reply[1], int) and isinstance(reply[2], dict)):
                return reply[1], reply[2]
        if len(buf) > 16384:
            break
    raise TimeoutError("USB reply timed out")


def discover():
    if serial is None:
        return None, "Install pyserial for USB"
    ports = candidates()
    for name in ports:
        port = None
        try:
            port = serial.Serial(name, 115200, timeout=0.04, write_timeout=0.25)
            deadline = time.monotonic() + 1.2
            # Never type commands into a REPL or unrelated serial device.
            while time.monotonic() < deadline:
                if port.readline(128).strip() == b"SMART-TRAFFIC-USB/1":
                    status, answer = exchange(port, "hello", {})
                    if status == 200 and answer.get("device") == "smart-traffic-v1":
                        return port, ""
                    break
        except (OSError, ValueError):
            pass
        if port:
            port.close()
    return None, ("Pico port busy or USB firmware missing" if ports else "No Pico USB port found")


class UsbBridge:
    def __init__(self, dispatch, handoff):
        self.dispatch = dispatch
        self.handoff = handoff
        self.port = None
        self.mode = "auto"
        self.reason = "Looking for Pico USB"
        self.lock = asyncio.Lock()
        self.generation = 0
        self.last_io = 0

    @property
    def local_active(self):
        return self.port is None and self.mode != "usb"

    def status(self):
        return {"mode": self.mode, "active": "usb" if self.port else
                ("local" if self.local_active else "offline"),
                "port": self.port.port if self.port else None,
                "message": self.reason, "generation": self.generation}

    def disconnect(self, reason):
        port, self.port = self.port, None
        self.reason = reason
        if port:
            try:
                port.close()
            except OSError:
                pass
            self.generation += 1
            if self.local_active:
                self.handoff()

    async def scan(self):
        if self.mode == "local":
            return
        if self.port:
            async with self.lock:
                if self.port and time.monotonic() - self.last_io > 1:
                    try:
                        await asyncio.to_thread(exchange, self.port, "hello", {})
                    except (OSError, ValueError):
                        self.disconnect("USB disconnected")
            return
        port, reason = await asyncio.to_thread(discover)
        async with self.lock:
            if self.mode == "local":
                if port:
                    port.close()
                return
            self.reason = reason
            if not port:
                return
            try:
                code, result = await asyncio.to_thread(exchange, port, "handoff", {})
                if code != 200 or not result.get("ready"):
                    raise OSError("Pico not ready")
            except (OSError, ValueError):
                port.close()
                self.reason = "Pico handshake failed"
                return
            self.port = port
            self.generation += 1
            self.last_io = time.monotonic()

    async def watch(self):
        while True:
            try:
                await self.scan()
            except Exception as exc:
                self.reason = "USB scan failed"
                print("USB scan:", exc)
            await asyncio.sleep(2)

    async def request(self, route, body):
        async with self.lock:
            if route == "GET /api/transport":
                return 200, self.status()
            if route == "POST /api/transport":
                mode = body.get("mode")
                if mode not in ("auto", "local", "usb"):
                    return 400, {"error": "Invalid USB mode"}
                self.mode = mode
                if mode == "local":
                    self.disconnect("")
                return 200, self.status()
            if route not in ("GET /api/state", "POST /api/sync", "POST /api/reset",
                             "GET /api/config", "POST /api/config"):
                return 404, {"error": "Unknown endpoint"}
            if self.port:
                try:
                    code, result = await asyncio.to_thread(exchange, self.port, route, body)
                    self.last_io = time.monotonic()
                except (OSError, ValueError):
                    self.disconnect("USB disconnected or timed out")
                    return 503, {"error": self.reason}
            elif self.local_active:
                code, result = self.dispatch(route, body)
            else:
                return 503, {"error": self.reason or "Waiting for Pico USB"}
            if code == 200 and "signals" in result:
                result["transport"] = self.status()
            return code, result
