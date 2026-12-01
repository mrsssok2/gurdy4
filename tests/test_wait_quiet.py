"""INC-2026-12-01-01: the quiet-machine gate also needs free RAM (a lock-less CPU job of another project left 1494 MB and
the Gazebo preflight refused the run right after the gate said quiet). Static checks: the gate looks at all three
conditions and never kills anything."""
import re
from pathlib import Path

S = (Path(__file__).resolve().parents[1] / "scripts/wait_quiet.sh").read_text()


def test_gate_checks_lock_gurdy3_and_ram():
    assert "gpu_lock.sh status" in S and "^gurdy3" in S and "free -m" in S
    assert 'MIN_RAM_MB="${MIN_RAM_MB:-3000}"' in S and '"$ram" -ge "$MIN_RAM_MB"' in S
    assert "/proc/loadavg" in S and 'MAX_LOAD="${MAX_LOAD:-3.0}"' in S


def test_gate_never_kills():
    assert not re.search(r"\b(pkill|killall|kill)\b", S.replace("never kills", ""))
