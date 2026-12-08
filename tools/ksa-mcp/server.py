#!/usr/bin/env python3
"""An MCP server that lets an agent fly a running KSA through the Airships mod's bridge.

The mod reads commands from <Documents>/My Games/Kitten Space Agency/logs/airships-bridge/in and
answers in .../out (src/Airships/Ksa/Bridge.cs). Files, not a network port: nothing listens, so no
other machine and no web page in the browser can reach the game. The pattern is KSArmory's
(tools/ksa-mcp/server.py there).

Stdlib only, plus Pillow if installed to shrink screenshots: MCP is JSON-RPC over stdin and
stdout, one message a line.

    python tools/ksa-mcp/server.py                      # serve MCP on stdio
    python tools/ksa-mcp/server.py cli status           # one tool from a shell
    python tools/ksa-mcp/server.py cli destination '{"lat": 35.37, "lon": -119.02, "engage": true}'
"""

from __future__ import annotations

import base64
import io
import json
import os
import sys
import time
from pathlib import Path

KSA_DIR = Path(os.environ.get("USERPROFILE", str(Path.home()))) / "Documents" / "My Games" / "Kitten Space Agency"
BRIDGE = KSA_DIR / "logs" / "airships-bridge"
LOG = KSA_DIR / "logs" / "LTAK.log"


class Refused(Exception):
    pass


def send(cmd: str, timeout: float = 20.0, **args) -> dict:
    """One command to the mod, and its reply. Raises Refused with the mod's own reason."""
    inbox, outbox = BRIDGE / "in", BRIDGE / "out"
    inbox.mkdir(parents=True, exist_ok=True)
    ident = f"{time.time_ns()}"
    body = {"id": ident, "cmd": cmd, **{k: v for k, v in args.items() if v is not None}}
    part = inbox / f"{ident}.json.part"
    part.write_text(json.dumps(body), encoding="utf-8")
    part.rename(inbox / f"{ident}.json")

    reply_path = outbox / f"{ident}.json"
    deadline = time.time() + timeout
    while time.time() < deadline:
        if reply_path.exists():
            try:
                reply = json.loads(reply_path.read_text(encoding="utf-8"))
            except (json.JSONDecodeError, PermissionError):
                time.sleep(0.05)
                continue
            reply_path.unlink(missing_ok=True)
            if not reply.get("ok"):
                raise Refused(reply.get("error") or "refused")
            return reply.get("data") or {}
        time.sleep(0.05)
    (inbox / f"{ident}.json").unlink(missing_ok=True)
    raise Refused(f"no reply to '{cmd}' in {timeout:.0f} s: is KSA running with the Airships mod?")


def _text(text: str) -> dict:
    return {"type": "text", "text": text}


def _json(data) -> list[dict]:
    return [_text(json.dumps(data, indent=1))]


def screenshot(ui: bool = True, width: int = 1600) -> list[dict]:
    data = send("screenshot", timeout=30, ui=ui)
    path = Path(data["file"])
    content = [_text(str(path))]
    try:
        from PIL import Image  # noqa: PLC0415 -- optional
        img = Image.open(path).convert("RGB")
        if img.width > width:
            img = img.resize((width, round(img.height * width / img.width)))
        buf = io.BytesIO()
        img.save(buf, "JPEG", quality=85)
        content.append({"type": "image", "data": base64.b64encode(buf.getvalue()).decode(), "mimeType": "image/jpeg"})
    except ImportError:
        content.append(_text("(Pillow is not installed, so no inline picture; the path above is the full-size file)"))
    return content


def log_tail(pattern: str = "", lines: int = 40) -> str:
    text = LOG.read_text(encoding="utf-8", errors="replace").splitlines()
    if pattern:
        text = [t for t in text if pattern.lower() in t.lower()]
    return "\n".join(t[:400] for t in text[-max(1, min(lines, 500)):])


def _num(desc: str) -> dict:
    return {"type": "number", "description": desc}


def _bool(desc: str) -> dict:
    return {"type": "boolean", "description": desc}


TOOLS = {
    "ksa_status": ("The flown craft: position, speed, lift, gas, fuel, power, fuel range flat out and at its most "
                   "efficient speed, and the autopilot's destination, route and status.", {}, [],
                   lambda a: _json(send("status"))),
    "ksa_vehicles": ("Every craft in the world, which are airships, and which is flown.", {}, [],
                     lambda a: _json(send("vehicles"))),
    "ksa_destination": ("Set the autopilot's destination for the flown airship; engage=true flies there at once. "
                        "Refused while the destination is locked unless force=true. Route planning runs in the "
                        "background: read ksa_status for it.",
                        {"lat": _num("deg"), "lon": _num("deg"), "engage": _bool("fly there now"),
                         "force": _bool("override a locked destination")}, ["lat", "lon"],
                        lambda a: _json(send("destination", **a))),
    "ksa_autopilot": ("Engage or disengage the autopilot (engage=true/false), or clear its destination (clear=true).",
                      {"engage": _bool("on or off"), "clear": _bool("forget the destination")}, [],
                      lambda a: _json(send("autopilot", **a))),
    "ksa_lock": ("Lock or unlock the destination pin (a locked pin ignores map clicks).",
                 {"locked": _bool("locked")}, ["locked"], lambda a: _json(send("lock", **a))),
    "ksa_controls": ("Set the flown airship's controls: throttle 0-1, generators, fans, top_up (hydrogen into the "
                     "cells), vent, gear_down, lights, pusher_mode (Auto, Cruise, Ground, MaxLift, Manual), pusher_angle (Manual). The autopilot, while "
                     "engaged, sets throttle and fans itself.",
                     {"throttle": _num("0..1"), "generators": _bool("on"), "fans": _bool("on"), "top_up": _bool("open"),
                      "vent": _bool("open"), "gear_down": _bool("down"), "lights": _bool("KSA's lights switch (U key)"),
                      "pusher_mode": {"type": "string", "enum": ["Auto", "Cruise", "Ground", "MaxLift", "Manual"]},
                      "pusher_angle": _num("Manual mode: every pusher's angle from level, deg, + up")}, [],
                     lambda a: _json(send("controls", **a))),
    "ksa_warp": ("Set the simulation speed (time warp), e.g. 1, 10.", {"x": _num("speed multiple")}, ["x"],
                 lambda a: _json(send("warp", **a))),
    "ksa_console": ("Run one KSA console command (as typed in the game's terminal). No output comes back.",
                    {"command": {"type": "string"}}, ["command"], lambda a: _json(send("console", **a))),
    "ksa_screenshot": ("Screenshot the game and return it inline (shrunk to width px) with the full-size file's path. "
                       "ui=false leaves the interface out.",
                       {"ui": _bool("include the interface"), "width": _num("px, default 1600")}, [],
                       lambda a: screenshot(bool(a.get("ui", True)), int(a.get("width", 1600)))),
    "ksa_spawn": ("Put a craft from the vehicle library (e.g. AirshipTest11) on the ground at lat/lon. It is not "
                  "flown until ksa_control picks it.",
                  {"craft": {"type": "string"}, "lat": _num("deg"), "lon": _num("deg"),
                   "agl_m": _num("spawn this high above the ground, m (default 0: on it)")}, ["craft", "lat", "lon"],
                  lambda a: _json(send("spawn", **a))),
    "ksa_control": ("Fly a named craft: the camera follows it and the controls drive it. A body id (e.g. Earth) only moves the camera to it.",
                    {"craft": {"type": "string"}}, ["craft"], lambda a: _json(send("control", **a))),
    "ksa_shadow": ("Read, or set live, the sun-shadow bias KSA renders with: normal_bias_cap_m (the mod's fix for "
                   "shadow acne on big hulls; 0 is KSA's own few-millimetre cap), normal_bias_texels, const_bias, "
                   "slope_bias; filter (Hard, Pcf, Pcss, or stock); ao_strength (ambient occlusion, 0 off, -1 back "
                   "to KSA's). Not saved: the mod's default returns on the next start.",
                   {"normal_bias_cap_m": _num("m"), "normal_bias_texels": _num("texels"), "const_bias": _num(""),
                    "slope_bias": _num(""), "filter": {"type": "string", "enum": ["Hard", "Pcf", "Pcss", "stock"]},
                    "ao_strength": _num("0 off, -1 KSA's own")}, [], lambda a: _json(send("shadow", **a))),
    "ksa_log": ("The Airships mod's log, newest last, optionally only lines containing pattern.",
                {"pattern": {"type": "string"}, "lines": _num("count, default 40")}, [],
                lambda a: [_text(log_tail(a.get("pattern", ""), int(a.get("lines", 40))))]),
}


def call(name: str, args: dict) -> tuple[list[dict], bool]:
    if name not in TOOLS:
        return [_text(f"no tool {name}")], True
    try:
        return TOOLS[name][3](args or {}), False
    except Refused as e:
        return [_text(str(e))], True
    except Exception as e:  # noqa: BLE001 -- a tool that throws must still answer
        return [_text(f"{type(e).__name__}: {e}")], True


def serve() -> None:
    def reply(ident, result=None, error=None):
        msg = {"jsonrpc": "2.0", "id": ident}
        msg["result" if error is None else "error"] = result if error is None else error
        sys.stdout.write(json.dumps(msg) + "\n")
        sys.stdout.flush()

    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            continue
        method, ident = msg.get("method"), msg.get("id")
        if ident is None:
            continue  # a notification
        if method == "initialize":
            version = (msg.get("params") or {}).get("protocolVersion", "2025-06-18")
            reply(ident, {"protocolVersion": version, "capabilities": {"tools": {"listChanged": False}},
                          "serverInfo": {"name": "ksa-airships", "version": "0.1"}})
        elif method == "ping":
            reply(ident, {})
        elif method == "tools/list":
            reply(ident, {"tools": [{"name": n, "description": t[0],
                                     "inputSchema": {"type": "object", "properties": t[1], "required": t[2]}}
                                    for n, t in TOOLS.items()]})
        elif method == "tools/call":
            params = msg.get("params") or {}
            content, is_error = call(params.get("name", ""), params.get("arguments") or {})
            reply(ident, {"content": content, "isError": is_error})
        else:
            reply(ident, error={"code": -32601, "message": f"no method {method}"})


def cli(argv: list[str]) -> int:
    name = argv[0] if argv[0].startswith("ksa_") else f"ksa_{argv[0]}"
    content, is_error = call(name, json.loads(argv[1]) if len(argv) > 1 else {})
    for c in content:
        print(c["text"] if c["type"] == "text" else f"[{c['mimeType']} image, {len(c['data'])} base64 chars]")
    return 1 if is_error else 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    if len(sys.argv) > 2 and sys.argv[1] == "cli":
        sys.exit(cli(sys.argv[2:]))
    serve()
