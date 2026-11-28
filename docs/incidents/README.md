# Incident log (`incidents.jsonl`)

One JSON object per line, appended whenever a root cause is found (rule since 2026-11-28; `tests/test_incidents.py`
checks the format). Only CONFIRMED root causes: hypotheses stay in the run analyses (docs/results/).

| field | meaning |
|---|---|
| `id` | `INC-YYYY-MM-DD-NN`, unique |
| `date` | when the incident happened (UTC, ISO 8601) |
| `robot` | which robot / backend: `gurdy4 (Gazebo)`, `gurdy4 (offline model)`, `gurdy4 (MuJoCo RL)`, ... |
| `symptom` | what was seen |
| `logs` | log / trace paths. `results/` is git-ignored and local to this machine; `tests/data/` excerpts are committed |
| `root_cause` | the confirmed cause |
| `evidence` | `{"status": "complete" \| "partial", "lines": [exact log lines with timestamps], "missing": "..."}`. `partial` = logs missing or not kept (offline findings, consoles, other projects) |
| `fix_commit` | the commit(s) with the fix |
| `test_added` | the test(s) that pin it (or an honest "none for ...") |

Backfill 2026-11-28 sources: the Gazebo `results/*/summary.json` / traces, `docs/results/*.md`, CLAUDE.md status and
commit messages. Not included: the numpy model's idle drift (~9 mm/s in y; no root cause yet) and the
`gurdy4/rl:np2` image build failures (network timeouts / a hash mismatch; worked around, not fixed).
