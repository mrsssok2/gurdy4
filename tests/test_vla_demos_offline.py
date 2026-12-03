"""Grasp VLA teacher demos on the OFFLINE numpy robot (dev smoke, CPU): the scripted claw mission records only its grasp
window, rows at 10 Hz in sim time, success = the model's ground truth, and the export selects them."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in ("ros2_ws/src/gurdy4_flight", "ros2_ws/src/gurdy4_walk", "ros2_ws/src/gurdy4_modes", "."):
    sys.path.insert(0, str(ROOT / p))

from gurdy4_core import vla_export as X  # noqa: E402
from gurdy4_flight.mission_runs import offline_backend  # noqa: E402
from gurdy4_flight.vla_demos import record_episode  # noqa: E402


def test_two_offline_demos_record_the_grasp_window_only(tmp_path):
    for k, seed in enumerate((3, 11)):
        d = record_episode(offline_backend, seed, tmp_path, k)
        meta = json.loads((d / "meta.json").read_text())
        rows = [json.loads(x) for x in (d / "steps.jsonl").read_text().splitlines()]
        assert meta["outcome"] in ("success", "fail") and meta["plan_seed"] == seed, meta
        assert len(rows) >= 10 and all(r["belly"] for r in rows)
        assert any(r["action"][3] == 1.0 for r in rows) and rows[0]["action"][3] == 0.0     # the close is inside
        dt = [b["t"] - a["t"] for a, b in zip(rows, rows[1:])]
        assert min(dt) > 0.099 and max(dt) < 0.151                                      # 10 Hz in sim time
    rep = X.selection_report([tmp_path])
    assert rep["recorded"] == 2 and rep["selected"] == rep["success"]


def test_deadline_stops_new_episodes(tmp_path, monkeypatch):
    """VLA_DEADLINE (epoch s): no episode starts unless it can end before it (estimate VLA_EP_EST_S, default 120 s)."""
    import time
    from gurdy4_flight.vla_demos import run_vla_demos
    monkeypatch.setenv("VLA_DEADLINE", str(time.time() + 30))
    res = run_vla_demos(offline_backend, out_dir=tmp_path)
    assert res["diag"]["outcomes"] == [] and res["diag"]["stopped_by_deadline"] is True and res["pass"] is False


def _disk(tmp_path, gb, age_s=0.0):
    import time
    f = tmp_path / "c_free.txt"
    f.write_text(f"{int(gb * 1e9)} {time.time() - age_s:.0f}\n")
    return f


def test_disk_guard_stops_new_episodes_below_3_gb_and_keeps_what_exists(tmp_path, monkeypatch):
    from gurdy4_flight.vla_demos import run_vla_demos
    monkeypatch.setenv("VLA_DISK_FILE", str(_disk(tmp_path, 2.5)))
    res = run_vla_demos(offline_backend, out_dir=tmp_path)
    assert res["diag"]["outcomes"] == [] and res["diag"]["stopped_by_disk"] is True


def test_disk_guard_fails_safe_on_a_stale_or_missing_reading(tmp_path, monkeypatch):
    from gurdy4_flight.vla_demos import c_free_bytes
    monkeypatch.setenv("VLA_DISK_FILE", str(_disk(tmp_path, 50, age_s=600)))
    assert c_free_bytes() == 0                                     # stale (> 120 s): treated as no space
    monkeypatch.setenv("VLA_DISK_FILE", str(tmp_path / "missing.txt"))
    assert c_free_bytes() == 0
    monkeypatch.setenv("VLA_DISK_FILE", str(_disk(tmp_path, 50)))
    assert c_free_bytes() == int(50e9)


def test_queue_pack_guard_on_stubs(tmp_path):
    """The queue with a stub recorder: below (data + 2 GB) free on C: the pack is SKIPPED and the summary says so."""
    import subprocess
    stub = tmp_path / "rec.sh"
    stub.write_text("#!/usr/bin/env bash\nd=results/vla_demos/2$(date +%s%N); mkdir -p $d/episodes/00000_seed1; "
                    "head -c 1000000 /dev/zero > $d/episodes/00000_seed1/x.bin; "
                    "echo '{\"diag\": {\"smoke\": {\"pass\": true}, \"outcomes\": [\"success\"], \"stopped_by_deadline\": false, "
                    "\"stopped_by_disk\": false}}' > $d/summary.json; exit 0\n")
    stub.chmod(0o755)
    work = tmp_path / "repo"
    (work / "scripts").mkdir(parents=True)
    import shutil
    shutil.copy(ROOT / "scripts/vla_tonight_queue.sh", work / "scripts/")
    vast = work / "scripts/vla_vast.sh"
    vast.write_text("#!/usr/bin/env bash\necho PACKED\n")
    vast.chmod(0o755)
    r = subprocess.run(["bash", "scripts/vla_tonight_queue.sh"], cwd=work, capture_output=True, text=True, timeout=60,
                       env={"PATH": "/usr/bin:/bin", "RECORDER": str(stub), "VLA_TEST_C_FREE": str(int(1.5e9)),
                            "DEADLINE": "2099-01-01T00:00:00+00:00", "HOME": str(tmp_path), "WATCH_S": "1"})
    assert "pack SKIPPED" in r.stdout and "PACKED" not in r.stdout, r.stdout + r.stderr
    r = subprocess.run(["bash", "scripts/vla_tonight_queue.sh"], cwd=work, capture_output=True, text=True, timeout=60,
                       env={"PATH": "/usr/bin:/bin", "RECORDER": str(stub), "VLA_TEST_C_FREE": str(int(50e9)),
                            "DEADLINE": "2099-01-01T00:00:00+00:00", "HOME": str(tmp_path), "WATCH_S": "1"})
    assert "PACKED" in r.stdout, r.stdout + r.stderr
