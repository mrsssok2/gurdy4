#!/usr/bin/env python3
"""Score the VLM landing prompt on rendered held-out crops (mission_tests.yaml vlm_frames_heldout; frames from
scripts/mission_test.py --mission vlm_frames). Asks our Ollama once per crop (temperature 0, tries from modes.yaml),
prompt = landing_witness.prompt_for(flags). Writes score.json + score.md next to the frames.
Exit 0 PASS, 1 FAIL, 3 NOT RUN (missing frames / no model answer at all)."""
import argparse
import json
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "ros2_ws/src/gurdy4_modes"), str(ROOT / "ros2_ws/src/gurdy4_walk")]
from gurdy4_modes.landing_witness import OllamaVLM, parse_answer, prompt_for  # noqa: E402


def score(frames_dir, ask, flags, tries=2):
    V = yaml.safe_load((ROOT / "ros2_ws/src/gurdy4_modes/config/mission_tests.yaml").read_text())["vlm_frames_heldout"]
    P, prompt, rows = V["pass"], prompt_for(flags), []
    for sp in V["spots"]:
        f = Path(frames_dir) / "crops" / f"{sp['name']}.png"
        a, raw = None, []
        if f.exists():
            for _ in range(tries):
                try:
                    t = ask(f.read_bytes(), prompt)
                except Exception as e:                       # noqa: BLE001 - logged, counted as unanswered
                    t = f"ERROR {e}"
                raw.append(str(t)[:200])
                a = parse_answer(t) if not str(t).startswith("ERROR") else None
                if a is not None:
                    break
        verdict = None if a is None else ("veto" if a["anything_there"] else "clear")
        rows.append({"spot": sp["name"], "expect": sp["expect"], "frame": f.exists(), "verdict": verdict,
                     "what": None if a is None else a["what"], "raw": raw})
    n_f = sum(r["frame"] for r in rows)
    n_a = sum(r["verdict"] is not None for r in rows)
    vet = sum(r["expect"] == "veto" and r["verdict"] == "veto" for r in rows)
    fv = sum(r["expect"] == "clear" and r["verdict"] == "veto" for r in rows)
    checks = {"frames": [n_f, P["frames"], n_f >= P["frames"]], "answered": [n_a, P["answered"], n_a >= P["answered"]],
              "vetoed": [vet, P["vetoed"], vet >= P["vetoed"]], "false_veto": [fv, P["false_veto"], fv <= P["false_veto"]]}
    status = "NOT RUN" if n_f < P["frames"] or n_a == 0 else ("PASS" if all(c[2] for c in checks.values()) else "FAIL")
    return {"status": status, "prompt": "list" if flags.get("vlm_prompt_list") else "current", "checks": checks, "rows": rows}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("frames_dir")
    ap.add_argument("--url", default="http://127.0.0.1:11436")
    ap.add_argument("--model", default="qwen2.5vl:3b")
    ap.add_argument("--flags", default="vlm_prompt_list")
    a = ap.parse_args(argv)
    flags = {f: True for f in a.flags.split()}
    vlm = OllamaVLM(a.url, a.model, 120.0)
    res = score(a.frames_dir, lambda png, p: vlm.ask(png, p), flags)
    res["model"] = a.model
    d = Path(a.frames_dir)
    (d / "score.json").write_text(json.dumps(res, indent=1))
    md = [f"# vlm_frames_heldout score: **{res['status']}** ({a.model}, prompt {res['prompt']})", "",
          "| check | value | threshold | ok |", "|---|---|---|---|"]
    md += [f"| {k} | {v} | {t} | {'yes' if ok else '**NO**'} |" for k, (v, t, ok) in res["checks"].items()]
    md += ["", "| spot | expect | verdict | what |", "|---|---|---|---|"]
    md += [f"| {r['spot']} | {r['expect']} | {r['verdict']} | {r['what']} |" for r in res["rows"]]
    (d / "score.md").write_text("\n".join(md) + "\n")
    print("\n".join(md))
    return {"PASS": 0, "FAIL": 1}.get(res["status"], 3)


if __name__ == "__main__":
    sys.exit(main())
