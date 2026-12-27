#!/usr/bin/env python3
"""Talk to one haptic glove over USB.

    pip install pyserial
    python glove.py                     feel a wall at half curl, see your fingers
    python glove.py --contact 0.4 --stiffness 0.3      closer and squishier
    python glove.py --calibrate         flat hand, then fist
    python glove.py --demo              the glove's own virtual balls
    python glove.py --click-test index  blind test: is the early click better?
    python glove.py --type "weigh index 400"           any command the glove knows

In your own program:

    from glove import Glove
    with Glove() as g:
        g.set_object("index", contact=0.5, stiffness=4.0)   # hard
        g.set_object("thumb", contact=0.4, stiffness=0.3)   # squishy
        while True:
            print(g.curl)              # five numbers, 0 = flat, 1 = fist

contact is where the finger meets the object, 0 (flat hand) to 1 (fist).
stiffness is in N per mm of squeeze: 4 is hard, 0.6 a tennis ball, 0.15 foam.
The glove is meant to release by itself if this program stops sending for 0.3 s.
Nothing here needs the BOOT button inside the forearm box.
"""
import argparse
import math
import random
import threading
import time

import serial
from serial.tools import list_ports

FINGERS = ("thumb", "index", "middle", "ring", "pinky")


class Glove:
    def __init__(self, port=None, rate=50):
        self.port = port or self._find_port()
        self.curl = [0.0] * 5        # 0 = flat, 1 = fist
        self.force = [0.0] * 5       # brake force the glove is asking for, N (estimate)
        self.touching = [False] * 5
        self.fault = [False] * 5     # line unhooked, sensor wire loose or range not calibrated
        self.fitted = [True] * 5     # which fingers are built, see fit()
        self.last_update = 0.0
        self.messages = []           # text replies from the glove
        self._objects = [None] * 5
        self._active = False         # True while objects are being sent
        self._lock = threading.Lock()
        self._running = True
        self._serial = serial.Serial(self.port, 115200, timeout=0.05, write_timeout=1)
        self._period = 1.0 / rate
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        self._hello(rate)
        self._writer = threading.Thread(target=self._write_loop, daemon=True)
        self._writer.start()

    # ----- what you call ---------------------------------------------------
    def set_object(self, finger, contact, stiffness=4.0):
        """Put something in the way of a finger. finger is a name, 0 to 4, or None for all."""
        for i in self._which(finger):
            self._objects[i] = (min(max(float(contact), 0.0), 1.0), max(float(stiffness), 0.02))

    def clear(self, finger=None):
        for i in self._which(finger):
            self._objects[i] = None

    def stop(self):
        """Let go of everything, and end a demo or a calibration."""
        self._quiet()
        self._send("stop")

    def demo(self, mm=0, stiffness=4.0):
        """Virtual ball run by the glove itself. mm=0 cycles hard, tennis and foam. stop() ends it."""
        self._quiet()
        self._send(f"demo {mm:.0f} {stiffness:.2f}")

    def buzz(self, finger=None, level=1.0, ms=80):
        for i in self._which(finger):
            self._send(f"buzz {i} {level:.2f} {int(ms)}")

    def calibrate(self, say=print):
        """Flat hand, then fist. Returns True if the glove saved the result."""
        return self._ask("cal", "cal: saved", 12, say)

    def rewind(self, say=print):
        """Find how hard the brakes may pull and still let go. Fist, then open hand."""
        return self._ask("rewind", "rewind: saved", 45, say)

    def weigh(self, finger, grams, say=print):
        """Measure one brake with a weight hung on its line, just above a table."""
        return self._ask(f"weigh {self._which(finger)[0]} {grams:.0f}", ". saved", 60, say)

    def jog(self, finger, degrees):
        """Turn one servo arm: 20 is loose, larger is tighter, 110 the most."""
        self._quiet()
        self._send(f"jog {self._which(finger)[0]} {degrees:.0f}")

    def touch(self):
        """Save the last jog angle as the point where that elastic goes taut."""
        self._send("touch")

    def flip(self):
        """This glove's servos turn the other way. Saved. Refit the arms afterwards."""
        self._quiet()
        self._send("flip")

    def fit(self, *fingers):
        """Say which fingers are built, for example fit("index"). fit() means all five. Saved."""
        bits = [FINGERS.index(f) if isinstance(f, str) else int(f) for f in fingers] or range(5)
        self._quiet()
        self._send("fingers " + " ".join(FINGERS[i] for i in bits))
        self.fitted = [i in bits for i in range(5)]

    def early_click(self, on=True):
        """Fire the contact click just ahead of contact. Lasts until power off."""
        self._send("click early" if on else "click normal")

    def type(self, text):
        """Send any typed command. Replies arrive in messages."""
        self._quiet()
        self._send(text)

    def close(self):
        if self._running:
            self._running = False
            self._writer.join(1)
            try:
                self._send("stop")
                self._send("stream 0")
                self._serial.flush()
            finally:
                self._reader.join(1)
                self._serial.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    # ----- the wiring underneath --------------------------------------------
    @staticmethod
    def _find_port():
        usb = [p.device for p in list_ports.comports() if p.vid in (0x10C4, 0x1A86, 0x0403, 0x303A)]
        if len(usb) != 1:
            raise SystemExit(f"Found {len(usb)} possible gloves {usb}. Choose one with --port.")
        return usb[0]

    @staticmethod
    def _which(finger):
        if finger is None:
            return range(5)
        return [FINGERS.index(finger) if isinstance(finger, str) else int(finger)]

    def _hello(self, rate):
        """Opening the port restarts the board, so ask until it answers."""
        end = time.time() + 6
        while time.time() < end:
            self._send("hello")
            time.sleep(0.25)
            if self.messages and any(m.startswith("hello glove") for m in self.messages):
                self._send(f"stream {rate}")
                return
        self._running = False
        self._serial.close()
        raise SystemExit(f"No glove answered on {self.port}.")

    def _quiet(self):
        """Forget the objects, so they do not talk over a command."""
        self._objects = [None] * 5
        self._active = False

    def _ask(self, command, success, seconds, say):
        self._quiet()
        seen = len(self.messages)
        topic = command.split()[0]
        self._send(command)
        good = False
        end = time.time() + seconds
        while time.time() < end:
            for text in self.messages[seen:]:
                seen += 1
                say(text)
                good = good or success in text
                if ": refused" in text or (topic != "weigh" and success in text) or text == "weigh: brake released":
                    return good
            time.sleep(0.05)
        return good

    def _send(self, text):
        with self._lock:
            self._serial.write((text + "\n").encode())

    def _write_loop(self):
        while self._running:
            objects = list(self._objects)
            if any(objects) or self._active:         # one last line after the final clear()
                self._active = any(objects)
                self._send("set " + " ".join(f"{o[0]:.3f} {o[1]:.2f}" if o else "-1 0" for o in objects))
            time.sleep(self._period)

    def _read_loop(self):
        buffer = b""
        while self._running:
            buffer += self._serial.read(self._serial.in_waiting or 1)
            *lines, buffer = buffer.split(b"\n")
            for raw in lines:
                self._handle(raw.decode("ascii", "ignore").strip())

    def _handle(self, text):
        part = text.split()
        if len(part) == 14 and part[0] == "s":
            try:
                self.curl = [float(v) for v in part[2:7]]
                self.force = [float(v) for v in part[7:12]]
                touch, fault = int(part[12]), int(part[13])
            except ValueError:
                return                       # damaged line, the next one follows
            self.touching = [bool(touch >> i & 1) for i in range(5)]
            self.fault = [bool(fault >> i & 1) for i in range(5)]
            self.last_update = time.time()
        elif text.startswith("# "):
            self.messages.append(text[2:])
        elif text.startswith("hello glove"):
            if len(part) == 5 and part[4].isdigit():
                self.fitted = [bool(int(part[4]) >> i & 1) for i in range(5)]
            self.messages.append(text)


def one_grab(g, finger, contact, stiffness):
    """Wait for one close and open of a finger."""
    i = FINGERS.index(finger)
    g.set_object(finger, contact, stiffness)
    while not g.touching[i]:
        time.sleep(0.01)
    while g.curl[i] > contact * 0.5:
        time.sleep(0.01)
    g.clear(finger)


def click_test(g, finger, pairs, contact, stiffness, ask=input):
    """Normal against early click, in random order. Cover your ears: the motors are audible."""
    wins = 0
    for n in range(1, pairs + 1):
        early_first = random.random() < 0.5
        for grab in (1, 2):
            g.early_click(early_first == (grab == 1))
            time.sleep(0.1)
            print(f"Pair {n} of {pairs}, grab {grab}: close your {finger} finger, then open it.")
            one_grab(g, finger, contact, stiffness)
        answer = ""
        while answer not in ("1", "2"):
            answer = ask("Which stop felt harder and more instant, 1 or 2? ").strip()
        wins += (answer == "1") == early_first
    g.early_click(False)
    luck = sum(math.comb(pairs, k) for k in range(wins, pairs + 1)) / 2 ** pairs
    print(f"Early click chosen {wins} of {pairs}. Guessing would do that well {luck:.1%} of the time.")
    print("Keep it: set CLICK_EARLY to true." if luck < 0.025 else "Not proven: leave it on normal.")
    return wins


def main():
    ap = argparse.ArgumentParser(description="Haptic glove demo")
    ap.add_argument("--port", help="for example COM5 or /dev/ttyUSB0")
    ap.add_argument("--contact", type=float, default=0.5, help="0 flat hand to 1 fist")
    ap.add_argument("--stiffness", type=float, default=4.0, help="N per mm: 4 hard, 0.15 foam")
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--rewind", action="store_true", help="find how hard the brakes may pull")
    ap.add_argument("--demo", action="store_true", help="the glove's own virtual balls")
    ap.add_argument("--click-test", metavar="FINGER", choices=FINGERS, help="blind test of the early click")
    ap.add_argument("--pairs", type=int, default=40, help="how many pairs for --click-test")
    ap.add_argument("--type", metavar="COMMAND", help="send one command and print the reply")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this long")
    a = ap.parse_args()
    with Glove(a.port) as g:
        if a.type:
            seen = len(g.messages)
            g.type(a.type)
            end = time.time() + (a.seconds or 40 if a.type.split()[0] in ("cal", "rewind", "weigh") else 1)
            while time.time() < end:
                for text in g.messages[seen:]:
                    seen += 1
                    print(text)
                    if text.startswith(("cal: saved", "rewind: saved", "weigh: brake released")) or ": refused" in text:
                        end = 0
                time.sleep(0.05)
            return
        if a.calibrate and not g.calibrate():
            return
        if a.rewind and not g.rewind():
            return
        if a.click_test:
            click_test(g, a.click_test, a.pairs, a.contact, a.stiffness)
            return
        if a.demo:
            g.demo()
        else:
            g.set_object(None, a.contact, a.stiffness)
        print("Close your hand. Ctrl+C to stop.")
        start = time.time()
        try:
            while not a.seconds or time.time() - start < a.seconds:
                cells = []
                for i, name in enumerate(FINGERS):
                    if not g.fitted[i]:
                        continue
                    bar = "#" * round(g.curl[i] * 8)
                    mark = "!" if g.fault[i] else "*" if g.touching[i] else " "
                    cells.append(f"{name} {bar:<8}{mark}{g.force[i]:3.1f} N")
                print("  ".join(cells), end="\r", flush=True)
                time.sleep(0.05)
        except KeyboardInterrupt:
            pass
        print()


if __name__ == "__main__":
    main()
