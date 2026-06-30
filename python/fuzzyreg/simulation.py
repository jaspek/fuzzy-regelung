"""A small, generic closed-loop simulation runner.

It is independent of the specific controller and plant: pass any controller
exposing ``.step(setpoint, measurement) -> result`` and any plant exposing
``.T`` and ``.step(power)``, plus a function mapping a step index to a
setpoint.  Returns one record per step.
"""
from __future__ import annotations


def simulate(controller, plant, setpoint_fn, steps: int = 60):
    """Run ``steps`` of the closed loop and return a list of per-step records.

    Each record is a dict with keys: step, time, setpoint, temp, error,
    d_error, power.
    """
    rows = []
    for k in range(steps):
        setpoint = setpoint_fn(k)
        measurement = plant.T
        result = controller.step(setpoint, measurement)
        rows.append(
            {
                "step": k,
                "time": k * plant.dt,
                "setpoint": setpoint,
                "temp": measurement,
                "error": result.error,
                "d_error": result.d_error,
                "power": result.power,
            }
        )
        plant.step(result.power)
    return rows
