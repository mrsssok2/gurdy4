# Gurdy 4.0 — walk + fly + carry

A light hybrid robot: an X quadcopter body with 4 rotors, 4 legs (3 joints each) for walking and landing, and a belly
claw that holds small objects while walking and while flying. ROS 2 Jazzy + Gazebo Harmonic. The brain (LLM agent,
voice, safety, fetch, VLN, perception) comes from Gurdy 3.0.

**Status:** prep stages S0 + S1 (parts, `lab4_air` world, reset harness). Design, budget, xacro, offline checks, and the mode manager + walk/fly decision on mocks
are done. Nothing has run in Gazebo yet. See `docs/design.md`, `docs/plan.md` and `CLAUDE.md`.

```
scripts/setup_venv.sh && scripts/test_host.sh
```
