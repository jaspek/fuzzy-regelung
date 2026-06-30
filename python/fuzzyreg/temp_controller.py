"""A reusable fuzzy PD temperature controller.

This is the Python twin of ``../c/temp_controller.c``.  It is decoupled from
any plant, any I/O and any ``__main__``, so you can drop the ``fuzzyreg``
package into any project and use the controller from your own control loop::

    from fuzzyreg import TemperatureController

    ctrl = TemperatureController()
    while True:
        temp = read_sensor()
        power = ctrl.step(setpoint, temp).power   # power in [-100, 100], <0 = cool
        drive_actuator(power)

``build_temperature_controller()`` returns the underlying generic
``FuzzyController`` if you would rather drive the engine directly.

  Inputs : error    e  = setpoint - measurement
           d_error  de = e(k) - e(k-1)   (computed internally)
  Output : power    in [-100, 100]   (negative = cool, positive = heat)

The rule base is the standard "diagonal" FAM matrix of a fuzzy PD controller:
the commanded power grows with ``error + d_error`` (error gives proportional
action, d_error the derivative/damping action)::

            de = N      de = ZE     de = P
    e = NB  | NB    |   NB      |   NS    |
    e = NS  | NB    |   NS      |   ZE    |
    e = ZE  | NS    |   ZE      |   PS    |
    e = PS  | ZE    |   PS      |   PB    |
    e = PB  | PS    |   PB      |   PB    |
"""
from __future__ import annotations

from dataclasses import dataclass

from .engine import (
    FuzzyController,
    Variable,
    tri,
    shoulder_left,
    shoulder_right,
)

# Ordered linguistic terms, centred on zero, used to generate the rule matrix.
ERROR_TERMS = ["NB", "NS", "ZE", "PS", "PB"]   # centred -2 .. +2
DERROR_TERMS = ["N", "ZE", "P"]                # centred -1 .. +1
POWER_TERMS = ["NB", "NS", "ZE", "PS", "PB"]   # centred -2 .. +2


def build_temperature_controller() -> FuzzyController:
    """Construct the low-level fuzzy PD controller (a generic FuzzyController)."""
    ctrl = FuzzyController(samples=401)  # output sampled every 0.5 units

    # ---- input: error ---------------------------------------------------- #
    error = Variable("error", -20.0, 20.0)
    error.add(shoulder_left("NB", -12.0, -4.0))
    error.add(tri("NS", -10.0, -5.0, 0.0))
    error.add(tri("ZE", -4.0, 0.0, 4.0))
    error.add(tri("PS", 0.0, 5.0, 10.0))
    error.add(shoulder_right("PB", 4.0, 12.0))
    ctrl.add_input(error)

    # ---- input: d_error -------------------------------------------------- #
    d_error = Variable("d_error", -10.0, 10.0)
    d_error.add(shoulder_left("N", -4.0, 0.0))
    d_error.add(tri("ZE", -3.0, 0.0, 3.0))
    d_error.add(shoulder_right("P", 0.0, 4.0))
    ctrl.add_input(d_error)

    # ---- output: power --------------------------------------------------- #
    power = Variable("power", -100.0, 100.0)
    power.add(shoulder_left("NB", -80.0, -40.0))
    power.add(tri("NS", -60.0, -30.0, 0.0))
    power.add(tri("ZE", -25.0, 0.0, 25.0))
    power.add(tri("PS", 0.0, 30.0, 60.0))
    power.add(shoulder_right("PB", 40.0, 80.0))
    ctrl.set_output(power)

    # ---- rule base: out term = saturate(e_centered + de_centered) -------- #
    for ei, e_term in enumerate(ERROR_TERMS):          # ei -> centred -2..2
        for di, de_term in enumerate(DERROR_TERMS):    # di -> centred -1..1
            s = (ei - 2) + (di - 1)
            s = max(-2, min(2, s))
            out_term = POWER_TERMS[s + 2]
            ctrl.add_rule([("error", e_term), ("d_error", de_term)], out_term)

    return ctrl


@dataclass
class ControlResult:
    """The output of one control step (so callers can log the internals)."""

    power: float    # commanded power, [-100, 100]
    error: float    # setpoint - measurement
    d_error: float  # change in error since the previous step


class TemperatureController:
    """Stateful wrapper that manages the derivative term across steps.

    Re-entrant: create as many independent instances as you like.
    """

    def __init__(self) -> None:
        self.system = build_temperature_controller()
        self._prev_error: float | None = None

    def reset(self) -> None:
        """Forget the previous error (e.g. after a long pause)."""
        self._prev_error = None

    def step(self, setpoint: float, measurement: float) -> ControlResult:
        """Run one control step and return the commanded power + internals."""
        error = setpoint - measurement
        # On the very first step there is no previous error, so d_error is 0.
        if self._prev_error is None:
            self._prev_error = error
        d_error = error - self._prev_error
        self._prev_error = error

        power = self.system.evaluate(error=error, d_error=d_error)
        return ControlResult(power=power, error=error, d_error=d_error)
