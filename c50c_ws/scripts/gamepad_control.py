#!/usr/bin/env python3
"""Flydigi Direwolf 4 manual control via the existing C50C gateway."""
import asyncio
import getpass
import math
import queue
import threading
from logging import LogRecord
from logging.handlers import RotatingFileHandler
from pathlib import Path
import os
import struct
import time

import aiohttp

DEVICE = "/dev/input/by-id/usb-Flydigi_Flydigi_Direwolf_4_Flydigi_Direwolf_4-joystick"
EVENT = struct.Struct("=IhBB")
A, B, X, Y, LB, RB = range(6)
GEARS = (200, 300, 400)
LONG_PRESS_MS = 800
TURN_LIMIT = 500  # In-place turn, mrad/s
MOVING_TURN_LIMITS = (400, 600, 800)  # mrad/s at full longitudinal stick
SEND_PERIOD = 0.05
DEADZONE = 3800


def steer_toward(target, previous, step):
    return max(previous - step, min(previous + step, target))


def write_diagnostics(samples):
    path = Path.home() / ".local/state/c50c/gamepad.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    handler = RotatingFileHandler(path, maxBytes=1_048_576, backupCount=2)
    try:
        while True:
            row = samples.get()
            handler.handle(LogRecord("gamepad", 20, "", 0, ",".join(map(str, row)), (), None))
    finally:
        handler.close()


def ramp(target, previous, step):
    if target * previous < 0:
        return 0
    return max(-abs(previous) - step, min(abs(previous) + step, target))


class Pad:
    def __init__(self, fd):
        self.fd = fd
        self.axes = {}
        self.buttons = set()
        self.gear = 0
        self.rb_since = None
        self.held = False
        self.generation = 0

    def speed(self):
        if self.buttons.intersection((A, B, X, Y)):
            return ((int(Y in self.buttons) - int(A in self.buttons)) * GEARS[self.gear],
                    (int(X in self.buttons) - int(B in self.buttons)) * TURN_LIMIT)
        x, y = (-self.axes.get(i, 0) for i in (0, 1))
        radius = math.hypot(x, y)
        if radius <= DEADZONE:
            return 0, 0
        forward = min(1.0, max(0.0, (abs(y) - DEADZONE) / (32767 - DEADZONE)))
        # Preserve forward speed when adding steering. Blend in the gear-dependent
        # limit continuously so switching between curves and pivot turns has no step.
        steering = min(1.0, max(0.0, (abs(x) - max(DEADZONE, 0.14 * abs(y)))
                           / (32767 - max(DEADZONE, 0.14 * abs(y)))))
        turn_limit = TURN_LIMIT + forward * (MOVING_TURN_LIMITS[self.gear] - TURN_LIMIT)
        return (round(math.copysign(forward, y) * GEARS[self.gear]),
                round(math.copysign(steering ** 1.15, x) * turn_limit))

    def neutral(self):
        return (not self.buttons.intersection((A, B, X, Y))
                and all(i in self.axes for i in (0, 1))
                and math.hypot(self.axes[0], self.axes[1]) <= DEADZONE)

    def shift(self, gear):
        self.gear = gear
        print("Speed limit:", GEARS[gear], "mm/s", flush=True)

    def update_hold(self, now_ms):
        if self.rb_since is not None and (now_ms - self.rb_since) % (1 << 32) >= LONG_PRESS_MS:
            self.shift(0)
            self.rb_since = None

    def poll(self):
        pressed = False
        while True:
            try:
                data = os.read(self.fd, EVENT.size)
            except BlockingIOError:
                if self.rb_since is not None and time.monotonic() - self.rb_local >= LONG_PRESS_MS / 1000:
                    self.shift(0)
                    self.rb_since = None
                return pressed and self.held
            if len(data) != EVENT.size:
                raise OSError("Gamepad disconnected")
            stamp, value, kind, index = EVENT.unpack(data)
            if kind & 127 == 2:
                self.axes[index] = value
            elif kind & 127 == 1:
                was_down = index in self.buttons
                if value:
                    self.buttons.add(index)
                else:
                    self.buttons.discard(index)
                if index == RB and kind == 1 and was_down != bool(value):
                    if value:
                        self.rb_since = stamp
                        self.rb_local = time.monotonic()
                    elif self.rb_since is not None:
                        self.update_hold(stamp)
                        if self.rb_since is not None:
                            self.shift((self.gear + 1) % len(GEARS))
                            self.rb_since = None
                if index != LB:
                    continue
                down = bool(value)
                if down != self.held:
                    self.generation += 1
                    pressed = (kind == 1 and down and self.neutral())
                self.held = down


async def drive(client, token, pad, samples):
    generation = pad.generation
    async with client.ws_connect("http://localhost:8765/ws",
                                 origin="http://localhost:8765") as ws:
        await ws.send_json({"type": "auth", "token": token})
        claimed = False
        requested = False
        seq = 0
        last_vx = last_wz = 0
        lease = None
        next_send = last_send = time.monotonic()
        next_sample = next_send
        deadline = time.monotonic() + 4
        try:
            while time.monotonic() < deadline:
                pad.poll()
                if not pad.held or pad.generation != generation:
                    return
                now = time.monotonic()
                if claimed and lease and now >= next_send:
                    target_vx, target_wz = pad.speed()
                    dt = min(now - last_send, SEND_PERIOD * 2)
                    last_vx = ramp(target_vx, last_vx, max(1, round(400 * dt)))
                    last_wz = (0 if target_vx == target_wz == 0 else
                               steer_toward(target_wz, last_wz, max(1, round(2400 * dt))))
                    seq += 1
                    await ws.send_json(dict(type="cmd", seq=seq, vx=last_vx, wz=last_wz, lease=lease))
                    last_send = now
                    next_send = now + SEND_PERIOD
                    if now >= next_sample:
                        try:
                            samples.put_nowait((round(time.time(), 3), pad.gear + 1,
                                pad.axes.get(0, 0), pad.axes.get(1, 0),
                                target_vx, target_wz, last_vx, last_wz))
                        except queue.Full:
                            pass
                        next_sample = now + 0.1
                # Short waits keep LB release responsive even between telemetry packets.
                try:
                    msg = await ws.receive_json(timeout=0.01)
                except asyncio.TimeoutError:
                    continue
                pad.poll()
                if not pad.held or pad.generation != generation:
                    return
                kind = msg.get("type")
                if kind == "hello" and not requested:
                    if not pad.neutral():
                        return
                    await ws.send_json({"type": "claim"})
                    requested = True
                elif kind == "claimed":
                    if not pad.neutral():
                        return
                    claimed = True
                    lease = msg.get("lease")
                    next_send = time.monotonic()
                    last_send = next_send - SEND_PERIOD
                    deadline = time.monotonic() + 0.25
                    print("Control ready", flush=True)
                elif kind == "error":
                    print("Gateway declined or released control", flush=True)
                    return
                elif kind == "telemetry" and claimed:
                    if not msg.get("fresh") or not msg.get("lease"):
                        return
                    lease = msg["lease"]
                    deadline = time.monotonic() + 0.25
        finally:
            if requested and not ws.closed:
                await ws.send_json({"type": "release"})


async def main():
    while True:
        try:
            fd = os.open(DEVICE, os.O_RDONLY | os.O_NONBLOCK)
            break
        except FileNotFoundError:
            await asyncio.sleep(1)
    samples = queue.Queue(maxsize=128)
    threading.Thread(target=write_diagnostics, args=(samples,), daemon=True).start()
    try:
        token = os.environ.get("C50C_CONTROL_TOKEN") or getpass.getpass("NX control gateway token: ")
        pad = Pad(fd)
        pad.poll()
        async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=4)) as client:
            print("Center stick, then hold LB. Release LB to stop.", flush=True)
            while True:
                if pad.poll():
                    await drive(client, token, pad, samples)
                await asyncio.sleep(0.01)
    finally:
        os.close(fd)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except (OSError, aiohttp.ClientError, asyncio.TimeoutError, TypeError, KeyboardInterrupt) as exc:
        raise SystemExit("Gamepad control stopped: " + type(exc).__name__)
