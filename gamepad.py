"""Host-side Python client and test CLI for the ESP32-C3 BLE Xbox gamepad bridge.

Zero third-party dependencies (uses macOS/POSIX termios directly without toggling
DTR/RTS, so opening/closing the port never resets the ESP32-C3 or drops BLE!).

CLI usage:
    python3 gamepad.py status
    python3 gamepad.py ping
    python3 gamepad.py nudge --ly 0.25 --duration 0.4
    python3 gamepad.py keys --scale 0.35

Library usage (e.g. from a LiDAR localization / navigation loop):
    from gamepad import Esp32Gamepad

    with Esp32Gamepad() as pad:
        pad.set_state(lx=0.0, ly=0.3)   # push left stick forward (30%)
        # Keep sending faster than the 300 ms deadman timeout; call stop() to center.
        pad.stop()
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import select
import sys
import termios
import threading
import time
import tty
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Iterable

BUTTONS: dict[str, int] = {
    "a": 0x0001,
    "b": 0x0002,
    "x": 0x0004,
    "y": 0x0008,
    "lb": 0x0010,
    "rb": 0x0020,
    "ls": 0x0040,
    "rs": 0x0080,
    "select": 0x0100,
    "view": 0x0100,
    "start": 0x0200,
    "menu": 0x0200,
    "guide": 0x0400,
    "xbox": 0x0400,
    "share": 0x0800,
}

HATS: dict[str, int] = {
    "center": 0,
    "none": 0,
    "n": 1,
    "up": 1,
    "ne": 2,
    "e": 3,
    "right": 3,
    "se": 4,
    "s": 5,
    "down": 5,
    "sw": 6,
    "w": 7,
    "left": 7,
    "nw": 8,
}


def find_default_port() -> str:
    candidates = sorted(glob.glob("/dev/cu.usbmodem*"))
    if not candidates:
        raise FileNotFoundError("No /dev/cu.usbmodem* port found; pass --port explicitly.")
    return candidates[0]


def _stick_to_int(v: float) -> int:
    clamped = max(-1.0, min(1.0, float(v)))
    return int(round(clamped * 32767))


def _trigger_to_int(v: float) -> int:
    clamped = max(0.0, min(1.0, float(v)))
    return int(round(clamped * 32767))


def parse_buttons(names: Iterable[str] | int) -> int:
    if isinstance(names, int):
        return names & 0x0FFF
    mask = 0
    for name in names:
        key = name.strip().lower()
        if not key:
            continue
        if key not in BUTTONS:
            raise ValueError(f"Unknown button {name!r}; choose from {', '.join(sorted(BUTTONS))}")
        mask |= BUTTONS[key]
    return mask


@dataclass
class PadState:
    lx: float = 0.0
    ly: float = 0.0
    rx: float = 0.0
    ry: float = 0.0
    lt: float = 0.0
    rt: float = 0.0
    hat: int = 0
    buttons: int = 0


class Esp32Gamepad:
    """Reset-free POSIX serial bridge to the ESP32-C3 BLE Xbox Series X gamepad.

    Coordinate convention (when invert_y=True, the default):
      lx, rx: -1.0 = full left, +1.0 = full right
      ly, ry: +1.0 = full up/forward, -1.0 = full down/backward
      lt, rt:  0.0 = released, +1.0 = fully pressed
    """

    def __init__(
        self,
        port: str | None = None,
        baud: int = 115200,
        invert_y: bool = True,
        stop_on_close: bool = True,
    ) -> None:
        self.port = port or find_default_port()
        self.invert_y = invert_y
        self.stop_on_close = stop_on_close
        self._rx_buf = bytearray()
        self._fd: int | None = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self._fd)
        # Raw 8N1 mode, CLOCAL, and clear HUPCL so closing never drops DTR/RTS and resets ESP32-C3.
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.HUPCL)) | termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        speed = getattr(termios, f"B{baud}", termios.B115200)
        attrs[4] = speed
        attrs[5] = speed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self._fd, termios.TCSANOW, attrs)
        self.drain_input()

    def close(self) -> None:
        if self._fd is not None:
            if self.stop_on_close:
                try:
                    self.stop()
                except OSError:
                    pass
            os.close(self._fd)
            self._fd = None

    def __enter__(self) -> "Esp32Gamepad":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def drain_input(self) -> list[str]:
        """Read and return any already-buffered lines from the ESP32."""
        assert self._fd is not None
        while True:
            try:
                chunk = os.read(self._fd, 1024)
            except BlockingIOError:
                break
            if not chunk:
                break
            self._rx_buf.extend(chunk)
        lines: list[str] = []
        while (idx := self._rx_buf.find(b"\n")) != -1:
            raw = bytes(self._rx_buf[:idx])
            del self._rx_buf[: idx + 1]
            text = raw.decode("utf-8", errors="replace").strip()
            if text:
                lines.append(text)
        return lines

    def _readline(self, timeout: float = 1.0) -> str | None:
        assert self._fd is not None
        deadline = time.monotonic() + timeout
        while True:
            idx = self._rx_buf.find(b"\n")
            if idx != -1:
                raw = bytes(self._rx_buf[:idx])
                del self._rx_buf[: idx + 1]
                return raw.decode("utf-8", errors="replace").strip()
            rem = deadline - time.monotonic()
            if rem <= 0:
                return None
            r, _, _ = select.select([self._fd], [], [], min(rem, 0.05))
            if r:
                try:
                    chunk = os.read(self._fd, 1024)
                    if chunk:
                        self._rx_buf.extend(chunk)
                except BlockingIOError:
                    pass

    def _send_line(self, line: str) -> None:
        assert self._fd is not None
        data = (line + "\n").encode("ascii")
        view = memoryview(data)
        while view:
            written = os.write(self._fd, view)
            view = view[written:]

    def _command(self, line: str, expect_prefix: str | None = None, timeout: float = 1.0) -> str:
        self.drain_input()
        self._send_line(line)
        deadline = time.monotonic() + timeout
        last = ""
        while True:
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise TimeoutError(f"Timed out waiting for reply to {line!r} (last={last!r})")
            text = self._readline(rem)
            if not text:
                continue
            last = text
            if expect_prefix is None or text.startswith(expect_prefix) or text.startswith("ERR"):
                return text

    def ping(self) -> float:
        t0 = time.monotonic()
        reply = self._command("PING", expect_prefix="PONG")
        if reply != "PONG":
            raise RuntimeError(f"Unexpected PING reply: {reply!r}")
        return (time.monotonic() - t0) * 1000.0

    def status(self) -> dict[str, str]:
        reply = self._command("STATUS", expect_prefix="STATUS")
        if not reply.startswith("STATUS"):
            raise RuntimeError(f"Unexpected STATUS reply: {reply!r}")
        out: dict[str, str] = {}
        for tok in reply.split()[1:]:
            if "=" in tok:
                k, v = tok.split("=", 1)
                out[k] = v
        return out

    def set_watchdog_ms(self, ms: int) -> str:
        return self._command(f"WATCHDOG {int(ms)}", expect_prefix="OK WATCHDOG")

    def pair(self) -> str:
        return self._command("PAIR", expect_prefix="OK PAIR")

    def clear_bonds(self) -> str:
        return self._command("CLEARBONDS", expect_prefix="OK CLEARBONDS")

    def stop(self) -> None:
        self._send_line("STOP")

    def set_state(
        self,
        lx: float = 0.0,
        ly: float = 0.0,
        rx: float = 0.0,
        ry: float = 0.0,
        lt: float = 0.0,
        rt: float = 0.0,
        hat: int | str = 0,
        buttons: int | Iterable[str] = 0,
    ) -> None:
        if isinstance(hat, str):
            hat = HATS[hat.strip().lower()]
        btn_mask = parse_buttons(buttons)
        y_sign = -1.0 if self.invert_y else 1.0
        cmd = (
            f"S {_stick_to_int(lx)} {_stick_to_int(ly * y_sign)} "
            f"{_stick_to_int(rx)} {_stick_to_int(ry * y_sign)} "
            f"{_trigger_to_int(lt)} {_trigger_to_int(rt)} "
            f"{int(hat)} 0x{btn_mask:03x}"
        )
        self._send_line(cmd)

    def hold(
        self,
        duration_s: float,
        *,
        hz: float = 50.0,
        lx: float = 0.0,
        ly: float = 0.0,
        rx: float = 0.0,
        ry: float = 0.0,
        lt: float = 0.0,
        rt: float = 0.0,
        hat: int | str = 0,
        buttons: int | Iterable[str] = 0,
    ) -> None:
        period = 1.0 / hz
        deadline = time.monotonic() + duration_s
        try:
            while True:
                self.set_state(lx=lx, ly=ly, rx=rx, ry=ry, lt=lt, rt=rt, hat=hat, buttons=buttons)
                rem = deadline - time.monotonic()
                if rem <= 0:
                    break
                time.sleep(min(period, rem))
        finally:
            self.stop()


def interactive_keys(pad: Esp32Gamepad, scale: float, hold_window: float = 0.45) -> None:
    print(
        f"Interactive controller test (scale={scale:.2f}, hold={hold_window:.2f}s). Keep Beni clear!\n"
        "  W/S/A/D : left stick (up/down/left/right)\n"
        "  I/K/J/L : right stick (up/down/left/right)\n"
        "  1/2/3/4 : A / B / X / Y    5/6 : LB / RB    7/8 : LT / RT\n"
        "  - / =   : decrease / increase scale (0.10..1.00)\n"
        "  SPACE   : stop / center    Q or Ctrl-C : quit\n"
        "Hold a key (or tap repeatedly); Space stops immediately."
    )
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    state = PadState()
    last_key_time = 0.0
    try:
        tty.setcbreak(fd)
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0.02)
            now = time.monotonic()
            if r:
                ch = sys.stdin.read(1)
                if ch in ("\x03", "q", "Q"):
                    break
                c = ch.lower()
                if c in ("-", "_"):
                    scale = max(0.10, round(scale - 0.10, 2))
                    print(f"\r[scale={scale:.2f}]                                        ", end="", flush=True)
                    continue
                if c in ("=", "+"):
                    scale = min(1.00, round(scale + 0.10, 2))
                    print(f"\r[scale={scale:.2f}]                                        ", end="", flush=True)
                    continue
                if c == " ":
                    pad.stop()
                    last_key_time = 0.0
                    print("\r[STOP]                                              ", end="", flush=True)
                    continue
                state = PadState()
                if c == "w":
                    state.ly = scale
                elif c == "s":
                    state.ly = -scale
                elif c == "a":
                    state.lx = -scale
                elif c == "d":
                    state.lx = scale
                elif c == "i":
                    state.ry = scale
                elif c == "k":
                    state.ry = -scale
                elif c == "j":
                    state.rx = -scale
                elif c == "l":
                    state.rx = scale
                elif c == "1":
                    state.buttons = BUTTONS["a"]
                elif c == "2":
                    state.buttons = BUTTONS["b"]
                elif c == "3":
                    state.buttons = BUTTONS["x"]
                elif c == "4":
                    state.buttons = BUTTONS["y"]
                elif c == "5":
                    state.buttons = BUTTONS["lb"]
                elif c == "6":
                    state.buttons = BUTTONS["rb"]
                elif c == "7":
                    state.lt = 1.0
                elif c == "8":
                    state.rt = 1.0
                else:
                    continue
                last_key_time = now

            if last_key_time and (now - last_key_time) <= hold_window:
                pad.set_state(
                    lx=state.lx, ly=state.ly, rx=state.rx, ry=state.ry,
                    lt=state.lt, rt=state.rt, hat=state.hat, buttons=state.buttons,
                )
                print(
                    f"\rL=({state.lx:+.2f},{state.ly:+.2f}) R=({state.rx:+.2f},{state.ry:+.2f}) "
                    f"T=({state.lt:.1f},{state.rt:.1f}) btn=0x{state.buttons:03x} [scale={scale:.2f}]   ",
                    end="", flush=True,
                )
            elif last_key_time:
                pad.stop()
                last_key_time = 0.0
                print("\r[CENTER]                                                        ", end="", flush=True)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        pad.stop()
        print("\nStopped.")


def sweep_circle(pad: Esp32Gamepad, stick: str, scale: float, duration_s: float, hz: float = 50.0) -> None:
    """Smoothly rotate left, right, or both sticks in a full circle (useful for calibration)."""
    period = 1.0 / hz
    t0 = time.monotonic()
    try:
        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= duration_s:
                break
            ang = 2.0 * math.pi * (elapsed / duration_s)
            x = scale * math.cos(ang)
            y = scale * math.sin(ang)
            lx, ly = (x, y) if stick in ("left", "both") else (0.0, 0.0)
            rx, ry = (x, y) if stick in ("right", "both") else (0.0, 0.0)
            pad.set_state(lx=lx, ly=ly, rx=rx, ry=ry)
            time.sleep(period)
    finally:
        pad.stop()


WEB_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>Beni ESP32 Controller</title>
<style>
  :root { color-scheme: dark; font-family: -apple-system, BlinkMacSystemFont, system-ui, sans-serif; }
  body { margin: 0; padding: 20px; background: #111318; color: #e8ecf1; display: flex; flex-direction: column; align-items: center; gap: 16px; user-select: none; }
  h1 { margin: 0; font-size: 18px; font-weight: 600; }
  .bar { display: flex; gap: 14px; align-items: center; flex-wrap: wrap; justify-content: center; background: #1a1e26; padding: 10px 16px; border-radius: 10px; border: 1px solid #2b3140; }
  .pill { padding: 3px 10px; border-radius: 999px; font-size: 12px; font-weight: 600; }
  .ok { background: #163b28; color: #5ee69c; }
  .bad { background: #421b22; color: #ff8596; }
  .pads { display: flex; gap: 28px; flex-wrap: wrap; justify-content: center; }
  .pad-wrap { display: flex; flex-direction: column; align-items: center; gap: 8px; }
  .pad { position: relative; width: 200px; height: 200px; border-radius: 50%; background: #181c24; border: 2px solid #30384a; touch-action: none; }
  .cross-h, .cross-v { position: absolute; background: #262c3a; pointer-events: none; }
  .cross-h { left: 10px; right: 10px; top: 99px; height: 2px; }
  .cross-v { top: 10px; bottom: 10px; left: 99px; width: 2px; }
  .knob { position: absolute; width: 46px; height: 46px; border-radius: 50%; background: #4f8cff; box-shadow: 0 0 14px rgba(79,140,255,.45); transform: translate(-50%,-50%); left: 100px; top: 100px; pointer-events: none; }
  .readout { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 13px; color: #a8b3c7; }
  .btns { display: flex; gap: 8px; flex-wrap: wrap; justify-content: center; }
  button.ctrl { background: #232936; color: #e8ecf1; border: 1px solid #364055; border-radius: 8px; padding: 8px 14px; font-size: 13px; font-weight: 600; cursor: pointer; }
  button.ctrl.active { background: #4f8cff; border-color: #7eb0ff; color: #09111f; }
  button.stop { background: #a82032; border-color: #d4394d; color: #fff; }
  .help { font-size: 12px; color: #8c96aa; text-align: center; max-width: 620px; line-height: 1.5; }
  kbd { background: #232936; border: 1px solid #384154; border-radius: 4px; padding: 1px 5px; font-size: 11px; }
</style>
</head>
<body>
  <h1>Beni ESP32 BLE Xbox Controller</h1>
  <div class="bar">
    <span id="ble" class="pill bad">BLE: checking...</span>
    <label>Scale: <input id="scale" type="range" min="0.1" max="1.0" step="0.05" value="0.90" /> <span id="scaleVal">0.90</span></label>
    <button id="stopBtn" class="ctrl stop">STOP (Space)</button>
  </div>
  <div class="pads">
    <div class="pad-wrap">
      <div class="pad" id="padL"><div class="cross-h"></div><div class="cross-v"></div><div class="knob" id="knobL"></div></div>
      <div class="readout" id="readL">Left (WASD): +0.00, +0.00</div>
    </div>
    <div class="pad-wrap">
      <div class="pad" id="padR"><div class="cross-h"></div><div class="cross-v"></div><div class="knob" id="knobR"></div></div>
      <div class="readout" id="readR">Right (IJKL / Arrows): +0.00, +0.00</div>
    </div>
  </div>
  <div class="btns" id="btnRow"></div>
  <div class="help">
    Hold multiple keys simultaneously (e.g. <kbd>W</kbd>+<kbd>D</kbd> to drive forward + turn, plus <kbd>J</kbd>/<kbd>L</kbd> or <kbd>←</kbd>/<kbd>→</kbd> on right stick).<br />
    Buttons: <kbd>1</kbd> A, <kbd>2</kbd> B, <kbd>3</kbd> X, <kbd>4</kbd> Y, <kbd>Q</kbd> LB, <kbd>E</kbd> RB, <kbd>U</kbd> LT, <kbd>O</kbd> RT, <kbd>Space</kbd> Emergency Stop.<br />
    Auto-centers immediately on key release, window blur, or after the ESP32 300 ms watchdog.
  </div>
<script>
const BUTTON_DEFS = [
  ["a", "A (1)", 0x0001, "Digit1"],
  ["b", "B (2)", 0x0002, "Digit2"],
  ["x", "X (3)", 0x0004, "Digit3"],
  ["y", "Y (4)", 0x0008, "Digit4"],
  ["lb", "LB (Q)", 0x0010, "KeyQ"],
  ["rb", "RB (E)", 0x0020, "KeyE"],
  ["select", "View", 0x0100, null],
  ["start", "Menu", 0x0200, null],
];

const keys = new Set();
const mouseBtns = new Set();
const drag = { L: { active: false, x: 0, y: 0 }, R: { active: false, x: 0, y: 0 } };
const scaleEl = document.getElementById("scale");
const scaleValEl = document.getElementById("scaleVal");
scaleEl.addEventListener("input", () => { scaleValEl.textContent = Number(scaleEl.value).toFixed(2); });

const btnRow = document.getElementById("btnRow");
const btnEls = {};
for (const [id, label, mask] of BUTTON_DEFS) {
  const b = document.createElement("button");
  b.className = "ctrl";
  b.textContent = label;
  const down = (e) => { e.preventDefault(); mouseBtns.add(mask); b.classList.add("active"); };
  const up = () => { mouseBtns.delete(mask); b.classList.remove("active"); };
  b.addEventListener("pointerdown", down);
  b.addEventListener("pointerup", up);
  b.addEventListener("pointerleave", up);
  b.addEventListener("pointercancel", up);
  btnRow.appendChild(b);
  btnEls[mask] = b;
}

function setupPad(el, which) {
  const update = (e) => {
    const r = el.getBoundingClientRect();
    let nx = (e.clientX - (r.left + r.width / 2)) / (r.width / 2 - 23);
    let ny = -((e.clientY - (r.top + r.height / 2)) / (r.height / 2 - 23));
    const mag = Math.hypot(nx, ny);
    if (mag > 1) { nx /= mag; ny /= mag; }
    drag[which].x = nx;
    drag[which].y = ny;
  };
  el.addEventListener("pointerdown", (e) => {
    el.setPointerCapture(e.pointerId);
    drag[which].active = true;
    update(e);
  });
  el.addEventListener("pointermove", (e) => { if (drag[which].active) update(e); });
  const end = () => { drag[which].active = false; drag[which].x = 0; drag[which].y = 0; };
  el.addEventListener("pointerup", end);
  el.addEventListener("pointercancel", end);
}
setupPad(document.getElementById("padL"), "L");
setupPad(document.getElementById("padR"), "R");

function emergencyStop() {
  keys.clear();
  mouseBtns.clear();
  drag.L.active = drag.R.active = false;
  drag.L.x = drag.L.y = drag.R.x = drag.R.y = 0;
  for (const el of Object.values(btnEls)) el.classList.remove("active");
  fetch("/stop", { method: "POST" }).catch(() => {});
}
document.getElementById("stopBtn").addEventListener("click", emergencyStop);

window.addEventListener("keydown", (e) => {
  if (e.code === "Space") { e.preventDefault(); emergencyStop(); return; }
  if (["ArrowUp","ArrowDown","ArrowLeft","ArrowRight"].includes(e.code)) e.preventDefault();
  keys.add(e.code);
});
window.addEventListener("keyup", (e) => { keys.delete(e.code); });
window.addEventListener("blur", emergencyStop);
document.addEventListener("visibilitychange", () => { if (document.hidden) emergencyStop(); });

function computeState() {
  const s = Number(scaleEl.value);
  let lx = (keys.has("KeyD") ? 1 : 0) - (keys.has("KeyA") ? 1 : 0);
  let ly = (keys.has("KeyW") ? 1 : 0) - (keys.has("KeyS") ? 1 : 0);
  if (lx || ly) { lx *= s; ly *= s; }
  if (drag.L.active) { lx = drag.L.x * s; ly = drag.L.y * s; }

  let rx = (keys.has("KeyL") || keys.has("ArrowRight") ? 1 : 0) - (keys.has("KeyJ") || keys.has("ArrowLeft") ? 1 : 0);
  let ry = (keys.has("KeyI") || keys.has("ArrowUp") ? 1 : 0) - (keys.has("KeyK") || keys.has("ArrowDown") ? 1 : 0);
  if (rx || ry) { rx *= s; ry *= s; }
  if (drag.R.active) { rx = drag.R.x * s; ry = drag.R.y * s; }

  const lt = keys.has("KeyU") ? 1.0 : 0.0;
  const rt = keys.has("KeyO") ? 1.0 : 0.0;

  let buttons = 0;
  for (const [, , mask, code] of BUTTON_DEFS) {
    const active = mouseBtns.has(mask) || (code && keys.has(code));
    if (active) buttons |= mask;
    btnEls[mask].classList.toggle("active", Boolean(active));
  }
  return { lx, ly, rx, ry, lt, rt, hat: 0, buttons };
}

function render(st) {
  const knobL = document.getElementById("knobL");
  const knobR = document.getElementById("knobR");
  knobL.style.left = `${100 + st.lx * 77}px`;
  knobL.style.top = `${100 - st.ly * 77}px`;
  knobR.style.left = `${100 + st.rx * 77}px`;
  knobR.style.top = `${100 - st.ry * 77}px`;
  document.getElementById("readL").textContent = `Left (WASD): ${st.lx >= 0 ? "+" : ""}${st.lx.toFixed(2)}, ${st.ly >= 0 ? "+" : ""}${st.ly.toFixed(2)}`;
  document.getElementById("readR").textContent = `Right (IJKL / Arrows): ${st.rx >= 0 ? "+" : ""}${st.rx.toFixed(2)}, ${st.ry >= 0 ? "+" : ""}${st.ry.toFixed(2)}`;
}

let wasNonNeutral = false;
let inFlight = false;
setInterval(() => {
  const st = computeState();
  render(st);
  const nonNeutral = st.lx !== 0 || st.ly !== 0 || st.rx !== 0 || st.ry !== 0 || st.lt !== 0 || st.rt !== 0 || st.buttons !== 0;
  if (!nonNeutral && !wasNonNeutral) return;
  if (inFlight) return;
  inFlight = true;
  wasNonNeutral = nonNeutral;
  fetch("/state", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(st),
  }).catch(() => {}).finally(() => { inFlight = false; });
}, 20);

async function pollStatus() {
  try {
    const r = await fetch("/status");
    const d = await r.json();
    const el = document.getElementById("ble");
    if (d.connected === "1") {
      el.textContent = `BLE: connected (${d.peer || "iPhone"})`;
      el.className = "pill ok";
    } else {
      el.textContent = "BLE: waiting for iPhone...";
      el.className = "pill bad";
    }
  } catch {
    const el = document.getElementById("ble");
    el.textContent = "Server offline";
    el.className = "pill bad";
  }
}
pollStatus();
setInterval(pollStatus, 2000);
</script>
</body>
</html>
"""


def run_web_server(pad: Esp32Gamepad, host: str, port: int, default_scale: float) -> None:
    pad_lock = threading.Lock()
    html_bytes = WEB_HTML.replace('value="0.90"', f'value="{default_scale:.2f}"').replace(
        '>0.90<', f'>{default_scale:.2f}<'
    ).encode("utf-8")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args) -> None:
            return

        def _json(self, code: int, payload: dict) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if self.path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html_bytes)))
                self.end_headers()
                self.wfile.write(html_bytes)
            elif self.path == "/status":
                with pad_lock:
                    st = pad.status()
                self._json(200, st)
            else:
                self.send_error(404)

        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            if self.path == "/stop":
                with pad_lock:
                    pad.stop()
                self._json(200, {"ok": True})
            elif self.path == "/state":
                try:
                    d = json.loads(raw.decode("utf-8"))
                    with pad_lock:
                        pad.set_state(
                            lx=float(d.get("lx", 0.0)),
                            ly=float(d.get("ly", 0.0)),
                            rx=float(d.get("rx", 0.0)),
                            ry=float(d.get("ry", 0.0)),
                            lt=float(d.get("lt", 0.0)),
                            rt=float(d.get("rt", 0.0)),
                            hat=int(d.get("hat", 0)),
                            buttons=int(d.get("buttons", 0)),
                        )
                    self._json(200, {"ok": True})
                except Exception as e:
                    self._json(400, {"error": str(e)})
            else:
                self.send_error(404)

    srv = ThreadingHTTPServer((host, port), Handler)
    print(f"Beni controller UI running at http://{host}:{port}  (Ctrl-C to quit)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
        with pad_lock:
            pad.stop()
        print("\nStopped.")


def main() -> int:
    ap = argparse.ArgumentParser(description="ESP32-C3 BLE Xbox gamepad bridge CLI")
    ap.add_argument("--port", help="Serial port (default: first /dev/cu.usbmodem*)")
    ap.add_argument("--no-invert-y", action="store_true", help="Send raw HID Y without inverting +up")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ping", help="Check serial connectivity and latency")
    sub.add_parser("status", help="Show BLE connection status, address, and watchdog")
    sub.add_parser("stop", help="Center sticks and release all buttons immediately")
    sub.add_parser("pair", help="Disconnect current peer and advertise for pairing")
    sub.add_parser("clear-bonds", help="Erase all stored BLE bonds and reboot ESP32")

    p_nudge = sub.add_parser("nudge", help="Hold a stick/trigger/button state briefly then center")
    p_nudge.add_argument("--lx", type=float, default=0.0)
    p_nudge.add_argument("--ly", type=float, default=0.0)
    p_nudge.add_argument("--rx", type=float, default=0.0)
    p_nudge.add_argument("--ry", type=float, default=0.0)
    p_nudge.add_argument("--lt", type=float, default=0.0)
    p_nudge.add_argument("--rt", type=float, default=0.0)
    p_nudge.add_argument("--hat", default="center")
    p_nudge.add_argument("--btn", action="append", default=[], help="Button name (repeatable)")
    p_nudge.add_argument("--duration", type=float, default=0.4, help="Seconds to hold (default 0.4)")

    p_tap = sub.add_parser("tap", help="Tap one or more Xbox buttons (e.g. a, b, x, y, lb, rb)")
    p_tap.add_argument("buttons", nargs="+")
    p_tap.add_argument("--duration", type=float, default=0.15)

    p_keys = sub.add_parser("keys", help="Interactive keyboard test loop")
    p_keys.add_argument("--scale", type=float, default=0.35, help="Stick deflection magnitude (0..1)")
    p_keys.add_argument("--hold", type=float, default=0.45, help="Release timeout seconds (default 0.45)")

    p_sweep = sub.add_parser("sweep", help="Sweep stick(s) smoothly in a circle (for calibration)")
    p_sweep.add_argument("--stick", choices=("left", "right", "both"), default="both")
    p_sweep.add_argument("--scale", type=float, default=1.0, help="Circle radius (0..1, default 1.0)")
    p_sweep.add_argument("--duration", type=float, default=3.0, help="Seconds per full circle")

    p_web = sub.add_parser("web", help="Local browser UI with true simultaneous multi-key & dual stick control")
    p_web.add_argument("--host", default="127.0.0.1")
    p_web.add_argument("--http-port", dest="http_port", type=int, default=8765)
    p_web.add_argument("--scale", type=float, default=0.9, help="Default stick scale (0.1..1.0)")

    args = ap.parse_args()
    readonly = args.cmd in ("ping", "status")
    with Esp32Gamepad(port=args.port, invert_y=not args.no_invert_y, stop_on_close=not readonly) as pad:
        if args.cmd == "ping":
            print(f"PONG ({pad.ping():.2f} ms) on {pad.port}")
        elif args.cmd == "status":
            st = pad.status()
            print(f"port={pad.port} " + " ".join(f"{k}={v}" for k, v in st.items()))
        elif args.cmd == "stop":
            pad.stop()
            print("STOP sent")
        elif args.cmd == "pair":
            print(pad.pair())
        elif args.cmd == "clear-bonds":
            print(pad.clear_bonds())
        elif args.cmd == "nudge":
            pad.hold(
                args.duration,
                lx=args.lx, ly=args.ly, rx=args.rx, ry=args.ry,
                lt=args.lt, rt=args.rt, hat=args.hat, buttons=args.btn,
            )
            print("Nudge complete (sticks centered)")
        elif args.cmd == "tap":
            pad.hold(args.duration, buttons=args.buttons)
            print(f"Tapped {'+'.join(args.buttons)}")
        elif args.cmd == "keys":
            interactive_keys(pad, max(0.05, min(1.0, args.scale)), hold_window=args.hold)
        elif args.cmd == "sweep":
            sweep_circle(pad, args.stick, max(0.05, min(1.0, args.scale)), args.duration)
            print(f"Swept {args.stick} stick(s) at scale={args.scale:.2f} (sticks centered)")
        elif args.cmd == "web":
            run_web_server(pad, args.host, args.http_port, max(0.1, min(1.0, args.scale)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
