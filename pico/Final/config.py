# Settings for main.py. On the laptop only PORT matters.


def _load_env(name=".env"):
    """Read KEY=VALUE lines from a .env file next to this one.

    Hand-rolled because MicroPython has no os.environ or python-dotenv.
    A missing file gives {} (fine on the laptop, which needs no WiFi).
    """
    try:
        here = __file__.replace("\\", "/").rpartition("/")[0]
    except NameError:
        here = ""
    try:
        with open(here + "/" + name if here else name, "rb") as fh:
            text = fh.read().decode()
    except OSError:
        return {}
    env = {}
    for line in text.split("\n"):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[7:]
        key, sep, value = line.partition("=")
        if not sep:
            continue
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
            value = value[1:-1]
        env[key.strip()] = value
    return env


_env = _load_env()

# WiFi credentials live in .env (copy .env.example). Upload it to the Pico
# together with the .py files: mpremote cp .env :
WIFI_SSID = _env.get("WIFI_SSID", "")
WIFI_PASSWORD = _env.get("WIFI_PASSWORD", "")
TRANSPORT = _env.get("TRANSPORT", "wifi" if WIFI_SSID else "usb").lower()

# Port of the HTTP API. 80 on the Pico; use 8080 on the laptop (80 needs admin).
PICO_PORT = 80
LAPTOP_PORT = 8080

# Optional physical LEDs (GPIO numbers). Leave as None if not wired.
# Phase A = north-south, phase B = east-west.
LED_PINS = {
    "A": {"red": None, "yellow": None, "green": None},
    "B": {"red": None, "yellow": None, "green": None},
}
# Optional pedestrian walk LEDs for crosswalks crossing road A / road B.
PED_LED_PINS = {"A": None, "B": None}
# Optional physical crossing button: GPIO number and which road it crosses.
BUTTON_PIN = None
BUTTON_ROAD = "A"

# Pico 2 W only. Set SIREN_MIC=1 in .env for GP26 instead of browser PCM.
SIREN_MIC = _env.get("SIREN_MIC", "0") == "1"
