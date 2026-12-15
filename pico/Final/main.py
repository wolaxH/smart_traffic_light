# HTTP API for the traffic signal controller.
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


# ----------------------------------------------------------------- HTTP server
REASONS = {200: "OK", 204: "No Content", 400: "Bad Request", 404: "Not Found"}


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
        if route == "GET /api/state":
            await respond(writer, 200, ctrl.state())
        elif route == "POST /api/sync":
            await respond(writer, 200, ctrl.sync(body))
        elif route == "POST /api/reset":
            ctrl.reset()
            await respond(writer, 200, ctrl.state())
        elif route == "GET /api/config":
            await respond(writer, 200, ctrl.params)
        elif route == "POST /api/config":
            await respond(writer, 200, ctrl.set_params(body))
        else:
            await respond(writer, 404, {"error": "unknown endpoint"})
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
        if hw.button_pressed():
            ctrl.ped_press(config.BUTTON_ROAD)
        ctrl.update()  # fixed-frequency recalculation
        await asyncio.sleep(1 / ctrl.params["UPDATE_HZ"])


async def main():
    if ON_PICO:
        connect_wifi()
        port = config.PICO_PORT
    else:
        port = config.LAPTOP_PORT
        if "--port" in sys.argv:
            port = int(sys.argv[sys.argv.index("--port") + 1])
    await asyncio.start_server(handle_client, "0.0.0.0", port)
    print("Signal controller API on port %d (%s)" % (port, sys.implementation.name))
    await control_loop()


asyncio.run(main())
