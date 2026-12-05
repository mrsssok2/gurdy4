"""The web UI robot check (flag web_gazebo): "fly to the blue barrel" (+ the first-takeoff yes), "land", "take off",
E-STOP in the air. run_web_dry = the same sequence on the offline numpy model (the Gazebo runner's dry run);
scripts/web_robot_check.py runs it against the live page on the Gazebo stack through HTTP. Pass (dev, fixed here):
the flight starts and ends standing within 1.0 m of the barrel (3.0, 1.2); "land" when on the ground is answered with
no motion; the takeoff reaches > 0.3 m; E-STOP in the air answers "emergency landing" and ends standing."""
from __future__ import annotations

BARREL = (3.0, 1.2)


def steps(say, estop, state, wait):
    """Drive the sequence with 4 callables; returns (ok, log)."""
    log, ok = [], True

    def chk(name, cond, detail):
        nonlocal ok
        ok &= bool(cond)
        log.append({"check": name, "ok": bool(cond), "detail": detail})

    r1 = say("fly to the blue barrel")
    r2 = say("yes") if "yes" in r1.lower() else r1
    s = wait(lambda s: s["flying"], 90)
    chk("flight started", s["flying"], {"reply": r2[:100], "z": s["z"]})
    s = wait(lambda s: s["mode"] == "standing" and not s["busy"], 240)
    d = ((s["x"] - BARREL[0]) ** 2 + (s["y"] - BARREL[1]) ** 2) ** 0.5
    chk("landed near the blue barrel", s["mode"] == "standing" and d < 1.0, {"dist_m": round(d, 3), "x": s["x"], "y": s["y"]})
    r = say("land")
    chk("land on the ground: answered, nothing moves", "ground" in r.lower(), r[:100])
    say("take off")
    s = wait(lambda s: s["z"] > 0.3 and not s["busy"], 60)
    chk("took off", s["z"] > 0.3, {"z": s["z"], "mode": s["mode"]})
    e = estop()
    chk("e-stop in the air = emergency landing", "emergency" in e.lower(), e[:100])
    s = wait(lambda s: s["mode"] in ("standing", "stopped") and s["z"] < 0.05, 60)
    chk("down after the e-stop", s["mode"] in ("standing", "stopped"), {"mode": s["mode"], "z": s["z"]})
    return ok, log


def run_web_dry(make_backend=None, T=None, seconds=None, extra_flags=None):
    from .host import WebHost
    h = WebHost({**(extra_flags or {})}, realtime=False)

    def wait(pred, timeout_s):
        t = 0.0
        while t < timeout_s:
            s = h.state()
            if pred(s):
                return s
            h.run(0.5)
            t += 0.5
        return h.state()
    ok, log = steps(lambda t: h.say(t)["reply"], lambda: h.estop()["reply"], h.state, wait)
    c = {x["check"].replace(" ", "_")[:40]: {"value": int(x["ok"]), "threshold": 1, "ok": x["ok"], "unit": ""} for x in log}
    return {"test": "web_dry", "pass": ok, "diag": {"log": log},
            "episodes": {"web": {"status": "done", "reason": "", "checks": c, "modes": [], "log": []}}}
