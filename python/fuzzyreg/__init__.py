"""fuzzyreg -- a small, dependency-free fuzzy (Mamdani) control toolkit.

Layers, from generic to specific:

* ``engine``         -- the reusable Mamdani inference engine.
* ``temp_controller``-- an example fuzzy PD temperature controller built on it.
* ``plant``          -- a thermal plant model for closed-loop demos.
* ``simulation``     -- a generic closed-loop runner.

Typical use::

    from fuzzyreg import TemperatureController
    ctrl = TemperatureController()
    power = ctrl.step(setpoint=60.0, measurement=21.5).power

Or drive the generic engine directly::

    from fuzzyreg import FuzzyController, Variable, tri, shoulder_left, shoulder_right
"""
from .engine import (
    INF,
    FuzzyController,
    Rule,
    Term,
    Variable,
    shoulder_left,
    shoulder_right,
    trap,
    trapmf,
    tri,
)
from .plant import ThermalPlant
from .simulation import simulate
from .temp_controller import (
    ControlResult,
    TemperatureController,
    build_temperature_controller,
)

__version__ = "1.0.0"

__all__ = [
    # engine
    "INF",
    "FuzzyController",
    "Rule",
    "Term",
    "Variable",
    "shoulder_left",
    "shoulder_right",
    "trap",
    "trapmf",
    "tri",
    # controller
    "ControlResult",
    "TemperatureController",
    "build_temperature_controller",
    # plant + simulation
    "ThermalPlant",
    "simulate",
]
