# HTTP and USB serial interfaces for the traffic signal controller.
# Runs unchanged on:
#   - the Pico 2 W (MicroPython): connects to WiFi, serves on port 80,
#     drives LEDs / reads the button if pins are set in config.py
#   - a laptop (CPython 3):  python main.py   -> http://localhost:8080
#
# Endpoints (JSON, see ../API.md):
#   GET  /api/state           current signal state
#   POST /api/sync            {"events":[...]} -> apply events, return state
#   POST /api/reset           clear counters, restart at phase A green
#   GET  /api/config          tuning parameters
#   POST /api/config          {"K_WC": 2, ...} -> update parameters

import sys
import _thread
import time
from siren import Detector, Microphone
import json

try:
    import asyncio
except ImportError:  # old MicroPython
    import uasyncio as asyncio

import config
from controller import Controller

ON_PICO = sys.implementation.name == "micropython"


# ------------------------------------------------------------ optional hardware
class Hardware:
    def __init__(self):
        self.leds = {}
        self.ped_leds = {}
        self.button = None
        self._btn_prev = 1
        if not ON_PICO:
            return
        from machine import Pin
        for phase, colors in config.LED_PINS.items():
            for color, pin in colors.items():
                if pin is not None:
                    self.leds[(phase, color)] = Pin(pin, Pin.OUT)
        for road, pin in config.PED_LED_PINS.items():
            if pin is not None:
                self.ped_leds[road] = Pin(pin, Pin.OUT)
        if config.BUTTON_PIN is not None:
            self.button = Pin(config.BUTTON_PIN, Pin.IN, Pin.PULL_UP)

    def show(self, signals, ped):
        for (phase, color), pin in self.leds.items():
            pin.value(1 if signals[phase] == color else 0)
        for road, pin in self.ped_leds.items():
            pin.value(1 if ped[road] == "walk" else 0)

    def button_pressed(self):
        """Edge-detect the (active-low) button; called at UPDATE_HZ = debounce."""
        if self.button is None:
            return False
        v = self.button.value()
        pressed = self._btn_prev == 1 and v == 0
        self._btn_prev = v
        return pressed


hw = Hardware()
ctrl = Controller(on_change=hw.show)
lock = _thread.allocate_lock()
detector = Detector("pcm")


def snapshot(body=None, reset=False):
    if reset:
        detector.reset()
    elif body:
        if detector.source == "pcm" and "police" in body:
            police = body["police"]
            vehicle = police.get("id") if isinstance(police, dict) else None
            if vehicle != detector.vehicle:
                detector.reset()
                detector.vehicle = vehicle
        detector.receive(body.get("pcm"))
    with lock:
        if reset:
            ctrl.reset()
        if body and "police" in body:
            ctrl.police_report(detector.report(body["police"]), detector.state()["detected"])
        state = ctrl.sync(body) if body is not None else ctrl.state()
    state["siren"] = detector.state()
    return state


def parameters(body=None):
    with lock:
        if body is not None:
            ctrl.set_params(body)
        return ctrl.params.copy()


def control_core():
    while True:
        with lock:
            if hw.button_pressed():
                ctrl.ped_press(config.BUTTON_ROAD)
            ctrl.update()
            delay = 1 / ctrl.params["UPDATE_HZ"]
        time.sleep(delay)


async def listen(mic):
    while True:
        if mic:
            mic.poll(detector)
        await asyncio.sleep_ms(5 if mic else 100)


def dispatch(route, body):
    if route == "GET /api/state":
        return 200, snapshot()
    if route == "POST /api/sync":
        return 200, snapshot(body)
    if route == "POST /api/reset":
        return 200, snapshot(reset=True)
    if route == "GET /api/config":
        return 200, parameters()
    if route == "POST /api/config":
        return 200, parameters(body)
    return 404, {"error": "unknown endpoint"}


def handoff():
    # A newly selected controller must not inherit stale queues or show an
    # immediate conflicting green. The normal all-red timer runs on Core 1.
    detector.reset()
    with lock:
        ctrl.reset(clearance=True)


def usb_reply(line):
    packet = json.loads(line)
    seq, route, body = packet
    if route == "hello":
        code, result = 200, {"device": "smart-traffic-v1"}
    elif route == "handoff":
        handoff()
        code, result = 200, {"ready": True}
    else:
        code, result = dispatch(route, body)
    return json.dumps([seq, code, result])


async def usb_loop(mic):
    import select
    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)
    buf = bytearray()
    overflow = False
    last = time.ticks_add(time.ticks_ms(), -1000)
    while True:
        if mic:
            mic.poll(detector)
        if time.ticks_diff(time.ticks_ms(), last) >= 500:
            print("SMART-TRAFFIC-USB/1")
            last = time.ticks_ms()
        # Bounded, nonblocking reads leave time for audio and device polling.
        for _ in range(512):
            if not poll.poll(0):
                break
            ch = sys.stdin.read(1)
            if not ch:
                break
            if ch == "\n":
                if buf and not overflow:
                    try:
                        print(usb_reply(buf.decode()))
                        last = time.ticks_ms()
                    except Exception:
                        print("Invalid USB request")
                buf = bytearray()
                overflow = False
            elif len(buf) < 8192:
                buf.append(ord(ch))
            else:
                overflow = True
        await asyncio.sleep_ms(1)


# ----------------------------------------------------------------- HTTP server
REASONS = {200: "OK", 204: "No Content", 400: "Bad Request", 404: "Not Found",
           503: "Service Unavailable"}
bridge = None


async def respond(writer, code, obj=None):
    body = b"" if obj is None else json.dumps(obj).encode()
    head = (
        "HTTP/1.1 %d %s\r\n"
        "Content-Type: application/json\r\n"
        "Content-Length: %d\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
        "Access-Control-Allow-Headers: Content-Type\r\n"
        "Cache-Control: no-store\r\n"
        "Connection: close\r\n\r\n" % (code, REASONS.get(code, ""), len(body))
    )
    writer.write(head.encode() + body)
    await writer.drain()


async def handle_client(reader, writer):
    try:
        line = await reader.readline()
        if not line:
            return
        parts = line.decode().split()
        if len(parts) < 2:
            return
        method, path = parts[0], parts[1].split("?")[0]

        length = 0
        while True:
            h = await reader.readline()
            if not h or h in (b"\r\n", b"\n"):
                break
            name, _, value = h.decode().partition(":")
            if name.strip().lower() == "content-length":
                length = int(value.strip())

        raw = b""
        while len(raw) < length:
            chunk = await reader.read(length - len(raw))
            if not chunk:
                break
            raw += chunk

        if method == "OPTIONS":  # CORS preflight
            await respond(writer, 204)
            return
        try:
            body = json.loads(raw.decode()) if raw else {}
        except ValueError:
            await respond(writer, 400, {"error": "invalid JSON"})
            return

        route = method + " " + path
        if not isinstance(body, dict):
            await respond(writer, 400, {"error": "expected JSON object"})
            return
        if bridge:
            code, result = await bridge.request(route, body)
        else:
            code, result = dispatch(route, body)
        await respond(writer, code, result)
    except Exception as e:  # never let one bad request kill the server
        print("request error:", e)
    finally:
        try:
            writer.close()
            await writer.wait_closed()
        except Exception:
            pass


# ------------------------------------------------------------------ main loop
def connect_wifi():
    import network
    import time
    if not config.WIFI_SSID:
        raise RuntimeError("WIFI_SSID not set: copy .env.example to .env, fill it in "
                           "and upload it to the Pico (mpremote cp .env :)")
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    wlan.connect(config.WIFI_SSID, config.WIFI_PASSWORD)
    for _ in range(30):
        if wlan.isconnected():
            break
        print("connecting to WiFi...")
        time.sleep(1)
    if not wlan.isconnected():
        raise RuntimeError("WiFi connection failed")
    ip = wlan.ifconfig()[0]
    print("Pico IP:", ip)
    return ip


async def control_loop():
    while True:
        if bridge and not bridge.local_active:
            await asyncio.sleep(0.1)
            continue
        if hw.button_pressed():
            ctrl.ped_press(config.BUTTON_ROAD)
        ctrl.update()  # fixed-frequency recalculation
        await asyncio.sleep(1 / ctrl.params["UPDATE_HZ"])


async def main():
    global bridge
    if not ON_PICO:
        import os
        folder = os.path.dirname(os.path.abspath(__file__))
        sys.path.insert(0, os.path.dirname(folder))
        sys.path.insert(0, os.path.join(folder, "..", "..", ".usb-libs"))
        from usb_host import UsbBridge
        bridge = UsbBridge(dispatch, handoff)
        port = config.LAPTOP_PORT
        if "--port" in sys.argv:
            port = int(sys.argv[sys.argv.index("--port") + 1])
        server = await asyncio.start_server(handle_client, "127.0.0.1", port)
        print("Signal controller API on port %d (auto USB)" % port)
        asyncio.create_task(bridge.watch())
        await control_loop()
        return

    if config.TRANSPORT == "wifi":
        connect_wifi()
        server = await asyncio.start_server(handle_client, "0.0.0.0", config.PICO_PORT)
    elif config.TRANSPORT != "usb":
        raise ValueError("TRANSPORT must be usb or wifi")
    mic = None
    if config.SIREN_MIC:
        import os
        if "RP2350" not in os.uname().machine.upper():
            raise RuntimeError("ADC DMA requires a Pico 2 W (RP2350)")
        mic = Microphone()
        detector.source = "adc"
    _thread.start_new_thread(control_core, ())
    if config.TRANSPORT == "usb":
        await usb_loop(mic)
    else:
        await listen(mic)


if __name__ == "__main__":
    asyncio.run(main())
