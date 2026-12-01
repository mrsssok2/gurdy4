#!/usr/bin/env bash
# gurdy4's OWN Ollama server for the brain's LLM planner (B4): port 11436 (11434 = a Windows Ollama, 11435 = Gurdy 3.0's),
# the shared model store ~/ollama_models READ-ONLY (OLLAMA_NOPRUNE=1: no blob pruning at start; nothing is pulled).
# GPU: start it only while holding ~/projects/.gpu_lock (the callers do). Stop kills ONLY the PID this script started,
# after checking it with ps (rule 11).
#   scripts/ollama_gurdy4.sh start | stop | status
set -uo pipefail
PORT="${GURDY4_OLLAMA_PORT:-11436}"
BIN="${OLLAMA_BIN:-$HOME/ollama/bin/ollama}"
PIDF="${XDG_RUNTIME_DIR:-/tmp}/gurdy4_ollama_${PORT}.pid"
LOG="${GURDY4_OLLAMA_LOG:-/tmp/gurdy4_ollama_${PORT}.log}"
up() { curl -fs -m 2 "http://127.0.0.1:$PORT/api/version" >/dev/null; }
case "${1:-status}" in
  start)
    if up; then echo "ollama already up on $PORT"; exit 0; fi
    [ -x "$BIN" ] || { echo "no ollama binary at $BIN"; exit 2; }
    OLLAMA_HOST="127.0.0.1:$PORT" OLLAMA_MODELS="$HOME/ollama_models" OLLAMA_NOPRUNE=1 OLLAMA_KEEP_ALIVE=10m \
      LD_LIBRARY_PATH=/usr/lib/wsl/lib nohup "$BIN" serve > "$LOG" 2>&1 &
    echo $! > "$PIDF"
    for _ in $(seq 60); do up && { echo "ollama up on $PORT (pid $(cat "$PIDF"))"; exit 0; }; sleep 1; done
    echo "ollama did not come up on $PORT: $LOG"; exit 2 ;;
  stop)
    [ -f "$PIDF" ] || { echo "no pid file ($PIDF): nothing of ours to stop"; exit 0; }
    P=$(cat "$PIDF")
    if ps -o cmd= -p "$P" 2>/dev/null | grep -q "ollama serve"; then
      kill "$P"; for _ in $(seq 20); do ps -p "$P" >/dev/null || break; sleep 0.5; done
      echo "stopped our ollama (pid $P)"
    else
      echo "pid $P is not our ollama serve (gone already): not killing anything"
    fi
    rm -f "$PIDF" ;;
  status) up && echo "up on $PORT" || echo "down on $PORT" ;;
esac
