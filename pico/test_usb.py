"""Exercise the laptop bridge and actual controller codec without a USB board."""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

root = Path(__file__).resolve().parent
sys.path[:0] = [str(root / "Final"), str(root.parent / ".usb-libs")]
import main
import usb_host


class Cable:
    port = "TEST-PORT"

    def __init__(self):
        self.connected = True
        self.buf = bytearray()
        self.sent = []

    def readline(self, size):
        return b"SMART-TRAFFIC-USB/1\r\n"

    def write(self, data):
        if not self.connected:
            raise OSError("Unplugged")
        self.sent.append(json.loads(data)[1])
        self.buf.extend(b'boot log\r\n["old",200,{}]\r\n')
        self.buf.extend(main.usb_reply(data.decode()).encode() + b"\r\n")
        return len(data)

    @property
    def in_waiting(self):
        return min(29, len(self.buf))

    def read(self, n):
        chunk = self.buf[:n]
        del self.buf[:n]
        return chunk

    def close(self):
        self.connected = False


class TestUSB(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.local = []
        self.bridge = usb_host.UsbBridge(self.dispatch, lambda: self.local.append("clearance"))

    def dispatch(self, route, body):
        self.local.append(route)
        return 200, {"signals": {}}

    async def attach(self):
        cable = Cable()
        with patch.object(usb_host, "candidates", return_value=[cable.port]), \
             patch.object(usb_host, "serial") as serial:
            serial.Serial.return_value = cable
            await self.bridge.scan()
        self.assertEqual(cable.sent, ["hello", "handoff"])
        return cable

    async def test_auto_and_reconnect(self):
        b = self.bridge
        self.assertTrue(b.local_active)
        cable = await self.attach()
        self.assertFalse(b.local_active)
        code, state = await b.request("POST /api/sync", {
            "sensors": {"N": {"radar": [[3, 210, 200, 0]], "tof": [3000]*6}},
            "police": {"id": 10, "crossing": False}, "pcm": ["A"*342+"=="]*3})
        self.assertEqual(code, 200)
        self.assertEqual(state["transport"]["active"], "usb")
        self.assertEqual(state["siren"]["frames"], 1)
        self.assertTrue(state["sensors_online"])
        self.assertEqual(state["signals"], {"A": "red", "B": "red"})
        self.assertFalse(self.local)
        self.assertIn("T_YELLOW", (await b.request("GET /api/config", {}))[1])
        self.assertEqual((await b.request("POST /api/reset", {}))[1]["siren"]["frames"], 0)
        cable.connected = False
        self.assertEqual((await b.request("POST /api/sync", {}))[0], 503)
        self.assertTrue(b.local_active)
        self.assertEqual(self.local, ["clearance"])
        await b.request("POST /api/sync", {})
        self.assertEqual(self.local[-1], "POST /api/sync")
        await self.attach()
        self.assertEqual(b.status()["active"], "usb")

    async def test_forced_modes(self):
        b = self.bridge
        await b.request("POST /api/transport", {"mode": "usb"})
        self.assertEqual((await b.request("GET /api/state", {}))[0], 503)
        self.assertFalse(self.local)
        cable = await self.attach()
        await b.request("POST /api/transport", {"mode": "local"})
        self.assertFalse(cable.connected)
        self.assertTrue(b.local_active)
        with patch.object(usb_host, "discover") as probe:
            await b.scan()
            probe.assert_not_called()

    async def test_unknown_device_receives_nothing(self):
        cable = Cable()
        cable.readline = lambda n: b"MicroPython REPL\r\n"
        with patch.object(usb_host, "candidates", return_value=[cable.port]), \
             patch.object(usb_host, "serial") as serial, \
             patch.object(usb_host.time, "monotonic", side_effect=[0, 0.1, 2]):
            serial.Serial.return_value = cable
            self.assertIsNone(usb_host.discover()[0])
        self.assertFalse(cable.sent)
        self.assertFalse(cable.connected)


if __name__ == "__main__":
    unittest.main()
