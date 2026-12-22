"""Run node web/test/tdoa.mjs | python pico/test_tdoa.py from the project root."""
import sys
import json
from Final import siren
from Final.controller import Controller

def check():
    seen = []
    for line in sys.stdin:
        actual, packets = json.loads(line)
        detector = siren.Detector("pcm")
        controller = Controller()
        for i, channels in enumerate(packets):
            siren.ticks_ms = lambda: i * 200
            detector.receive(channels)
            report = detector.report({"id": 1, "crossing": False,
                                      "phase": "B" if actual in "NS" else "A"})
            controller.police_report(report, detector.state()["detected"])
            if i < 6:
                assert not controller.priority
        assert detector.direction == actual, (actual, detector.state())
        assert detector.state()["mic_hz"] == [1000, 1000, 1000]
        detector.receive([packets[0][0], packets[2][1], packets[0][2]])
        assert detector.state()["mic_hz"] == [750, 1000, 750]
        siren.ticks_ms = lambda: 3000
        assert detector.state()["mic_hz"] == [0, 0, 0]
        assert controller.priority == ("A" if actual in "NS" else "B")
        seen.append(actual)
    assert sorted(seen) == sorted("NSEW"*3)
    assert siren.localize([bytes([128])*256]*3) is None
    assert siren.localize([bytes(range(256))]*3) is None
    print("Passed:", len(seen), "direction and phase cases, silence and identical channels")

if __name__ == "__main__":
    check()
