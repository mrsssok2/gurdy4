"""scripts/ollama_gurdy4.sh: our own server (port 11436, never Gurdy 3.0's 11435 or the Windows 11434), the shared model
store read-only (OLLAMA_NOPRUNE), and a stop that kills only the PID it started after checking it with ps (rule 11)."""
import re
from pathlib import Path

S = (Path(__file__).resolve().parents[1] / "scripts/ollama_gurdy4.sh").read_text()


def test_own_port_and_read_only_store():
    assert 'PORT="${GURDY4_OLLAMA_PORT:-11436}"' in S and "OLLAMA_NOPRUNE=1" in S
    assert not re.search(r"\$BIN\"?\s+(pull|rm|create|push)", S) and "rm -rf" not in S


def test_stop_is_exact_pid_after_ps():
    assert not re.search(r"\b(pkill|killall)\b", S)
    assert 'ps -o cmd= -p "$P"' in S and 'kill "$P"' in S
