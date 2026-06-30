"""A first-order thermal plant model, used by the demo and tests.

This models "the thing being controlled" so a closed loop can run without real
hardware.  It is independent of the controller and the engine, and is not
needed when you deploy the controller against a real plant.
"""
from __future__ import annotations

from dataclasses import dataclass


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
        """Advance the plant one time step; return the new temperature."""
        self.T += (self.dt / self.C) * (self.gain * power - self.U * (self.T - self.T_amb))
        return self.T
