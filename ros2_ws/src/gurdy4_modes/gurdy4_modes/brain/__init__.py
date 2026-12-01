"""Brain integration (stage S7, flag brain_flight, off): a router in front of the unchanged, vendored Gurdy 3.0 agent
and a Gurdy 4.0 flight agent (takeoff / fly_to / land / fetch). docs/brain_integration_plan.md."""
from .agent import FlightAgent, Reply  # noqa: F401
from .router import BrainRouter, Routed  # noqa: F401
from .specs import TOOLS, validate_call  # noqa: F401
