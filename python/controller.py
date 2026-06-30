"""Worked example: a fuzzy PD temperature controller plus a thermal plant.

This is the Python twin of ``../c/controller.c``.  It builds the very same
controller (same membership functions, same rule base, same defuzzification
resolution) and simulates the same first-order thermal plant, so the two
programs print matching numbers.

  Inputs : error    e  = set-point - temperature    [degC]
           d_error  de = e(k) - e(k-1)  (per step)   [degC/step]
  Output : power    u  in [-100, 100]  (negative = cool, positive = heat)

The rule base is the standard "diagonal" FAM matrix of a fuzzy PD controller:
the commanded power grows with ``e + de`` (e gives proportional action, de the
derivative/damping action)::

            de = N      de = ZE     de = P
    e = NB  | NB    |   NB      |   NS    |
    e = NS  | NB    |   NS      |   ZE    |
    e = ZE  | NS    |   ZE      |   PS    |
    e = PS  | ZE    |   PS      |   PB    |
    e = PB  | PS    |   PB      |   PB    |
"""
from __future__ import annotations

from dataclasses import dataclass

from fuzzy import (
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
    """Construct the fuzzy PD temperature controller."""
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
class ThermalPlant:
    """First-order thermal plant.

        T(k+1) = T(k) + (dt/C) * (gain*power - U*(T(k) - T_amb))

    Steady state for constant power: ``T = T_amb + gain*power/U``.
    """

    T_amb: float = 20.0   # ambient temperature           [degC]
    C: float = 45.0       # thermal capacitance           [J/degC]
    U: float = 0.6        # heat-loss coefficient         [W/degC]
    gain: float = 2.0     # actuator gain                 [W/%]
    dt: float = 1.0       # time step                     [s]
    T: float = 20.0       # current temperature (starts at ambient)

    def step(self, power: float) -> float:
        self.T += (self.dt / self.C) * (self.gain * power - self.U * (self.T - self.T_amb))
        return self.T


def setpoint_at(step: int) -> float:
    """Set-point profile: heat to 60 degC, then drop to 40 at step 30 to show
    the controller commanding cooling (negative power)."""
    return 60.0 if step < 30 else 40.0


def simulate(steps: int = 60):
    """Run the closed-loop simulation and return a list of per-step records.

    Each record is a dict with keys: step, time, setpoint, temp, error,
    d_error, power.
    """
    ctrl = build_temperature_controller()
    plant = ThermalPlant()

    prev_error = None
    rows = []
    for k in range(steps):
        setpoint = setpoint_at(k)
        error = setpoint - plant.T
        if prev_error is None:
            prev_error = error
        d_error = error - prev_error
        prev_error = error

        power = ctrl.evaluate(error=error, d_error=d_error)

        rows.append(
            {
                "step": k,
                "time": k * plant.dt,
                "setpoint": setpoint,
                "temp": plant.T,
                "error": error,
                "d_error": d_error,
                "power": power,
            }
        )
        plant.step(power)

    return rows
