"""Recognise alternating tones and localise the simulated three-channel source."""
import time
import binascii

try:
    from time import ticks_ms, ticks_diff
except ImportError:
    def ticks_ms():
        return int(time.monotonic() * 1000)

    def ticks_diff(a, b):
        return a - b


def tone(samples):
    # Two Goertzel bins, 256 unsigned 8-bit samples at 16 kHz.
    # Q10 coefficients = round(2048 * cos(2*pi*f/16000)).
    mean = sum(samples) >> 8
    a = b = c = d = energy = 0
    for v in samples:
        x = v - mean
        energy += x * x
        a, b = x + ((1960 * a) >> 10) - b, a
        c, d = x + ((1892 * c) >> 10) - d, c
    if energy < 256 * 4:
        return 0
    low = a*a + b*b - ((1960*a) >> 10)*b
    high = c*c + d*d - ((1892*c) >> 10)*d
    if max(low, high) < 55 * energy:
        return 0
    return 750 if low > high else 1000


def lag(reference, other):
    # Normalised cross-correlation. A 14 cm baseline spans at most 6.53
    # samples at 16 kHz, less than half a cycle of the higher demo tone.
    best = 0
    delay = None
    for shift in range(-7, 8):
        dot = energy = power = 0
        for i in range(8, 248, 2):
            a = reference[i] - 128
            b = other[i + shift] - 128
            dot += a * b
            energy += a * a
            power += b * b
        if dot > 0 and min(energy, power) > 480:
            score = (dot / energy) * (dot / power)
            if score > best:
                best, delay = score, shift
    return delay if best > 0.85 else None


def localize(frames):
    # Equilateral array ordered north, southwest, southeast. Positive Z is south.
    left = lag(frames[0], frames[1])
    right = lag(frames[0], frames[2])
    if left is None or right is None:
        return None
    x = (left - right) / 6.531
    z = -(left + right) / 11.311
    if not 0.65 < x*x + z*z < 1.4 or abs(abs(x) - abs(z)) < 0.3:
        return None
    if abs(x) > abs(z):
        return "E" if x > 0 else "W"
    return "S" if z > 0 else "N"


class Detector:
    def __init__(self, source):
        self.source = source
        self.reset()

    def reset(self):
        self.vehicle = self.direction = self.candidate = None
        self.votes = 0
        self.mic_hz = [0, 0, 0]
        self.sampled_at = None
        self.hz = self.changes = self.frames = 0
        self.last = self.changed = self.hit = None

    def feed(self, frame, others=()):
        hz = tone(frame)
        now = ticks_ms()
        self.sampled_at = now
        self.mic_hz[0] = hz
        if self.source == "pcm":
            self.mic_hz[1] = tone(others[0]) if others else 0
            self.mic_hz[2] = tone(others[1]) if others else 0
        self.frames += 1
        if not hz:
            return False
        if self.last is None or ticks_diff(now, self.last) > 600:
            self.changes = 0
            self.changed = now
        elif hz != self.hz:
            interval = ticks_diff(now, self.changed)
            self.changes = self.changes + 1 if 160 <= interval <= 850 else 0
            self.changed = now
            if self.changes >= 3:
                self.hit = now
        self.last, self.hz = now, hz
        return True

    def receive(self, data):
        if self.source != "pcm":
            return
        channels = data if isinstance(data, list) else [data]
        if len(channels) not in (1, 3) or any(not isinstance(v, str) or len(v) != 344 for v in channels):
            return
        try:
            frames = [binascii.a2b_base64(v) for v in channels]
        except ValueError:
            return
        if any(len(f) != 256 for f in frames) or not self.feed(frames[0], frames[1:]):
            return
        if len(frames) == 3 and not self.direction:
            estimate = localize(frames)
            self.votes = self.votes + 1 if estimate and estimate == self.candidate else 1
            self.candidate = estimate
            if self.votes >= 3:
                self.direction = estimate

    def report(self, police):
        if self.source == "adc" or not isinstance(police, dict):
            return police
        if not self.direction:
            return None
        return {"phase": "A" if self.direction in ("N", "S") else "B",
                "crossing": police.get("crossing", True)}

    def state(self):
        now = ticks_ms()
        return {"source": self.source, "frames": self.frames,
                "mic_hz": self.mic_hz if self.sampled_at is not None and
                          ticks_diff(now, self.sampled_at) < 600 else [0, 0, 0],
                "vehicle": self.vehicle, "direction": self.direction,
                "hz": self.hz if self.last is not None and ticks_diff(now, self.last) < 600 else 0,
                "detected": self.hit is not None and ticks_diff(now, self.hit) < 1300}


class Microphone:
    # RP2350 only. Endless DMA wraps inside one aligned 2 KiB ring.
    # Each half represents 64 ms. Read only from the completed half.
    def __init__(self):
        import rp2
        from machine import ADC, Pin, mem32
        from uctypes import addressof
        self.adc = ADC(Pin(26))
        base = 0x400a0000
        self.storage = bytearray(4095)
        offset = (-addressof(self.storage)) & 2047
        self.start = addressof(self.storage) + offset
        view = memoryview(self.storage)[offset:offset+2048]
        self.windows = (view[:256], view[1024:1280])
        self.active = 0
        dma = self.dma = rp2.DMA()
        mem32[base] = 1  # enable ADC0, stop continuous sampling
        mem32[base+16] = (3000-1) << 8  # 48 MHz / 3000
        mem32[base+8] = (1 << 24) | 11  # threshold 1, DREQ, shift to uint8, FIFO
        while not (mem32[base+8] & 256):
            _ = mem32[base+12]
        ctrl = dma.pack_ctrl(size=0, inc_read=False, inc_write=True,
                             ring_sel=True, ring_size=11, treq_sel=48)
        dma.config(read=base+12, write=self.start, count=0xf0000000,
                   ctrl=ctrl, trigger=True)
        mem32[base] = 9  # START_MANY

    def poll(self, detector):
        active = (self.dma.write >> 10) & 1
        if active != self.active:
            self.active = active
            detector.feed(self.windows[1-active])
