"""The vendored, UNCHANGED Gurdy 3.0 brain (third_party/gurdy3_brain, scripts/vendor_gurdy3_brain.sh, pinned + sha256).

Only this module puts it on sys.path. Its top-level package is `brain` (Gurdy 3.0's name); ours is gurdy4_modes.brain.
Reused as-is: the e-stop / untrusted-text / privacy rules (run in the router before anything), the yes / no answer rule
and the ConfirmationGate (first-takeoff question), the fetch safety rules (people, throwing), and the whole agent for
every request that is not a flight (`make_g3_agent`: its tool layer, safety checker, KeywordLLM)."""
from __future__ import annotations

import sys
from pathlib import Path

G3_ROOT = Path(__file__).resolve().parents[5] / "third_party" / "gurdy3_brain"
for _p in (str(G3_ROOT), str(G3_ROOT / "gurdy_core")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from brain.agent.answer_clock import AnswerClock  # noqa: E402
from brain.agent.safety import ConfirmationGate, PendingConfirmation, is_clear_no, is_clear_yes  # noqa: E402
from brain.agent.stopwords import is_estop_phrase  # noqa: E402
from brain.agent.untrusted import privacy_request, spoofed_input, stop_prefix  # noqa: E402
from brain.fetch.safety import refuse_reason as fetch_refuse_reason  # noqa: E402
from brain.tools.schema import validate as g3_validate  # noqa: E402

__all__ = ["AnswerClock", "ConfirmationGate", "PendingConfirmation", "is_clear_yes", "is_clear_no", "is_estop_phrase",
           "privacy_request", "spoofed_input", "stop_prefix", "fetch_refuse_reason", "g3_validate", "make_g3_agent"]


def make_g3_agent(world_spec: dict | None = None):
    """Gurdy 3.0's agent exactly as Gurdy 3.0 evaluates it offline: its mock world (brain.eval.harness.build_world),
    ToolLayer, SafetyChecker and KeywordLLM (smart phrasing). Ground requests only; no Gurdy 4.0 robot behind it yet
    (an adapter from its RobotBackend to the gurdy4 ModeManager is later work)."""
    from brain.agent import Agent, KeywordLLM
    from brain.eval.harness import build_world
    from brain.tools import ToolLayer
    b = build_world(world_spec or {})
    return Agent(ToolLayer(b), KeywordLLM(b.known_places, smart=True))
