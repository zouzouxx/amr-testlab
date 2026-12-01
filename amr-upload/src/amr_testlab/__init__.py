"""AMR TestLab: scenario-driven automated testing for mobile robots."""

from .loader import ScenarioError, load_scenario, load_scenarios, select_scenarios
from .model import RunResult, Scenario
from .simulator import SimulationOptions, run_scenario

__all__ = [
    "RunResult",
    "Scenario",
    "ScenarioError",
    "SimulationOptions",
    "load_scenario",
    "load_scenarios",
    "run_scenario",
    "select_scenarios",
]

__version__ = "0.1.0"
