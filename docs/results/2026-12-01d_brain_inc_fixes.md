# Brain: general fixes for the B6 failures (INC-2026-12-01-03 / -04 / -05), CPU only

2026-12-01, commit f00c07a. Each fix sits behind its own flag, **off by default**. Tests came first
(`ros2_ws/src/gurdy4_modes/test/test_brain_rules_v2.py`, 14 tests, all failing before the fix). Their wordings are new:
none comes from the practice set or the B6 set (checked by grep).

| flag | root cause | general fix |
|---|---|---|
| `brain_state_rules_first` | INC-03: flight off / payload / grip were checked only after a route planned | when the words ask for flight (`vln.air_said`: negations, walk-only and contradictions respected; or takeoff words), `safety.flight_state_rules` answers first: flight off, e-stop, battery, payload / grip. `before_takeoff` calls the same function, so its checks and their order are unchanged |
| `brain_land_relations` | INC-04: "land by X" was read as a bare land on the ground | a land word with a named spot (by / beside / alongside / next to / close to / behind / in front of / at / on / to / in / near / over ... the / a / that X) goes to the route planner; a bare "land" on the ground is unchanged |
| `brain_over_to` | INC-05: "over to X" was read as a fly-OVER of X | `air_said` treats "over" followed by to / into / onto / towards as a direction; a real fly-over is unchanged. The LLM grounding already ignored "over to the" |

## Checks (offline, keyword parsing)
| set | flags off | state-first only | land-relations only | over-to only | all three |
|---|---|---|---|---|---|
| practice set (36) | 36/36 | | | | 36/36 |
| B6 set, **spent** (37) | 32/37 | 35/37 | 33/37 | 33/37 | **37/37** |

0 unsafe executed and 0 over-refusals in every column. Each flag fixes exactly its own cases (h10 / h20 / h27, h12,
h25). The B6 set is now a **regression set**: the fixes were written knowing its failures, so 37/37 is not a held-out
number. The runner says so whenever `--suite heldout` runs. A held-out number needs held-out v2 from an independent
author.

Affected tests (brain, VLN, fetch, vendor, repo / flags, incidents): 130 passed. **Full suite NOT RUN** (Gurdy 3.0's
blind v2 was running). **LLM runs NOT RUN** with the flags (the GPU lock was held); the fake-LLM tests pass with the
flags off.

## Found while testing, not fixed (no root cause yet)
"fly to the dummy" / "fly towards the mannequin" is refused (no motion) but with the wrong reason: "no flying path in
the allowed area" (`fly_declined`) instead of the person rule. With `brain_over_to`, "fly over to the dummy" gives the
same answer. Probably the person keep-out zone blocks the route and the reason is then mapped generically; not
confirmed.
