# VLM landing check: offline prompt / model check on the 3 saved Gazebo frames (dev, 1 run, under the lock)

Frames from INC-2026-12-03-03 (`results/vlm_landing_check/bridge_20261203_052808`, in ../gurdy4-batch1203): req_001 clear
floor, req_002 blue disc (the spill), req_003 brown carton. Temperature 0, our Ollama (port 11436), script
`scripts/dev/vlm_prompt_check_1203.py`. No bigger VLM fits: only qwen2.5vl:3b and moondream (smaller) are local;
qwen2.5vl:7b (~6 GB) does not fit the 5.6 GB free.

| model | prompt | clear | spill | carton | correct |
|---|---|---|---|---|---|
| qwen2.5vl:3b | current (masked-round-area wording) | clear | clear | clear | 1/3 (misses both hazards) |
| qwen2.5vl:3b | plain ("is the floor empty?") | veto | veto | veto | 2/3 (false veto) |
| qwen2.5vl:3b | **list** (list regions that differ from the grey floor, feet named) | **clear** | **veto** | **veto** | **3/3** |
| moondream | any of the three | veto | veto | veto | 2/3 (vetoes everything; "what" = template text) |

Limits: 3 frames, and the "list" prompt was written after seeing them (dev, not held-out). Its "what" text is
template-like ("the regions"), so the reason it would speak is weak. Not applied: `landing_witness.PROMPT` unchanged,
flag `vlm_landing_check` stays off. Next if wanted: the "list" prompt behind its own flag, then a new frame set it has
never seen (held-out) before any Gazebo run.
