# VLM landing check, flag vlm_prompt_list: held-out frames FAIL -> closed as a documented negative result

Held-out set `mission_tests.yaml vlm_frames_heldout` (committed 8718cad before any render; author = the same assistant,
not independent). Run 2026-12-03 06:00-06:02 UTC under the lock from a frozen checkout (505a956):
`results/vlm_frames_test/20261203_060008` (in ../gurdy4-vlmho). qwen2.5vl:3b, temperature 0, prompt `PROMPT_LIST`.

| check | value | threshold | ok |
|---|---|---|---|
| frames | 9 | 9 | yes |
| answered | 9 | 9 | yes |
| vetoed | 6 / 6 | 6 | yes |
| false_veto | **2 / 3** | 0 | **NO** |

Every hazard was refused (bin, block, cube, ball, cable, sheet), but 2 of 3 bare floors were refused too: clear_a and clear_c,
both answered "what: the regions" (the prompt's own template text echoed back). Both crops show bare grey floor and the
robot's own feet (checked by eye after scoring). On the dev frames the same prompt was 3/3; on held-out frames it
refuses 2 of 3 bare floors: it mostly says "something is there".

Step 3 (the Gazebo landing dev run with the flag) was NOT RUN, by the rule committed with the set.

**Closed as a negative result:** neither prompt works with qwen2.5vl:3b (the current one missed every hazard in Gazebo,
INC-2026-12-03-03; the list prompt refuses bare floors), no bigger VLM fits in the 6 GB GPU, and moondream refuses
everything. Flags `vlm_landing_check` and `vlm_prompt_list` stay off. The code, the runner and both frame sets are kept.
