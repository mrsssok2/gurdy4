"""Flag vlm_prompt_list (off): the VLM landing check asks the 'list the regions that differ from the grey floor' prompt
(docs/results/2026-12-03b_vlm_prompt_check.md: current prompt 1/3, this one 3/3 on the 3 dev frames)."""
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "ros2_ws/src/gurdy4_modes"), str(ROOT / "ros2_ws/src/gurdy4_walk")]
from gurdy4_modes.landing_witness import PROMPT, PROMPT_LIST, prompt_for  # noqa: E402


def test_flag_is_off_by_default():
    assert yaml.safe_load((ROOT / "config/flags.yaml").read_text())["vlm_prompt_list"] is False


def test_prompt_choice_follows_the_flag():
    assert prompt_for({}) == PROMPT and prompt_for({"vlm_prompt_list": False}) == PROMPT
    assert prompt_for({"vlm_prompt_list": True}) == PROMPT_LIST != PROMPT
    assert "anything_there" in PROMPT_LIST and "feet" in PROMPT_LIST


def test_the_witness_asks_the_chosen_prompt():
    src = (ROOT / "ros2_ws/src/gurdy4_modes/gurdy4_modes/landing_witness.py").read_text()
    assert "self.vlm.ask(png, self.prompt, meta)" in src
    assert "prompt=prompt_for(flags)" in (ROOT / "ros2_ws/src/gurdy4_flight/gurdy4_flight/mission_runs.py").read_text()
