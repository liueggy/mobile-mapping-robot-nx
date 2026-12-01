#!/usr/bin/env python3
"""Flydigi Direwolf 4 manual control via the existing C50C gateway."""
import asyncio
import getpass
import os
import struct
import time

import aiohttp

DEVICE = "/dev/input/by-id/usb-Flydigi_Flydigi_Direwolf_4_Flydigi_Direwolf_4-joystick"
EVENT = struct.Struct("=IhBB")
A, B, X, Y, LB, RB = range(6)
GEARS = (200, 300, 400)
LONG_PRESS_MS = 800
TURN_LIMIT = 500  # mrad/s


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
        def scale(axis, limit):
            value = self.axes[axis]
            fraction = min(1.0, max(0, abs(value) - 5000) / 27767)
            return round((-1 if value > 0 else 1) * limit * fraction)
        if self.buttons.intersection((A, B, X, Y)):
            return ((int(Y in self.buttons) - int(A in self.buttons)) * GEARS[self.gear],
                    (int(X in self.buttons) - int(B in self.buttons)) * TURN_LIMIT)
        return scale(1, GEARS[self.gear]), scale(0, TURN_LIMIT)

    def neutral(self):
        return (not self.buttons.intersection((A, B, X, Y))
                and all(axis in self.axes and abs(self.axes[axis]) <= 5000 for axis in (0, 1)))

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


async def drive(client, token, pad):
    generation = pad.generation
    async with client.ws_connect("http://localhost:8765/ws",
                                 origin="http://localhost:8765") as ws:
        await ws.send_json({"type": "auth", "token": token})
        claimed = False
        requested = False
        seq = 0
        last_vx = last_wz = 0
        deadline = time.monotonic() + 4
        try:
            while time.monotonic() < deadline:
                pad.poll()
                if not pad.held or pad.generation != generation:
                    return
                try:
                    msg = await ws.receive_json(timeout=0.04)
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
                    deadline = time.monotonic() + 0.25
                    print("Control ready", flush=True)
                elif kind == "error":
                    print("Gateway declined or released control", flush=True)
                    return
                elif kind == "telemetry" and claimed:
                    if not msg.get("fresh") or not msg.get("lease"):
                        return
                    vx, wz = pad.speed()
                    vx = ramp(vx, last_vx, 3)
                    wz = ramp(wz, last_wz, 50)
                    last_vx, last_wz = vx, wz
                    seq += 1
                    await ws.send_json(dict(type="cmd", seq=seq, vx=vx, wz=wz,
                                            lease=msg["lease"]))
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
    try:
        token = os.environ.get("C50C_CONTROL_TOKEN") or getpass.getpass("NX control gateway token: ")
        pad = Pad(fd)
        pad.poll()
        async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=4)) as client:
            print("Center stick, then hold LB. Release LB to stop.", flush=True)
            while True:
                if pad.poll():
                    await drive(client, token, pad)
                await asyncio.sleep(0.02)
    finally:
        os.close(fd)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except (OSError, aiohttp.ClientError, asyncio.TimeoutError, TypeError, KeyboardInterrupt) as exc:
        raise SystemExit("Gamepad control stopped: " + type(exc).__name__)
