"""Radar Capture V3 — defensive perimeter detection simulation.

Python engine + scenario runner + event log + local web GUI, with a
C++17 Kalman tracking / jamming-detection core under ``cpp/``.
Simulation only: nothing is transmitted and no real sensor is read.
"""

from .engine import RadarEngine
from .eventlog import EventLog
from .jamming import (
    JammingAssessment,
    JammingDetector,
    JammingLevel,
    RfObservation,
    RfSensorNode,
    simulate_jammer,
)
from .models import Alert, SensorTile, StepEvent, Track
from .scenarios import (
    DEFAULT_SCENARIO,
    SCENARIOS,
    Scenario,
    SimulationRunner,
    get_scenario,
    list_scenarios,
)

__version__ = "3.0.0"

__all__ = [
    "RadarEngine",
    "Alert",
    "SensorTile",
    "StepEvent",
    "Track",
    "EventLog",
    "SimulationRunner",
    "Scenario",
    "SCENARIOS",
    "DEFAULT_SCENARIO",
    "get_scenario",
    "list_scenarios",
    "JammingAssessment",
    "JammingDetector",
    "JammingLevel",
    "RfObservation",
    "RfSensorNode",
    "simulate_jammer",
]
