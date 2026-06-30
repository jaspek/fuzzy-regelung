"""Sanity tests for the fuzzyreg engine, controller and closed loop.

Run directly (no dependencies)::

    python test_fuzzy.py

or under pytest if you have it::

    pytest test_fuzzy.py
"""
from __future__ import annotations

from fuzzyreg import (
    FuzzyController,
    TemperatureController,
    ThermalPlant,
    Variable,
    build_temperature_controller,
    shoulder_left,
    shoulder_right,
    simulate,
    trapmf,
    tri,
)
from demo import setpoint_at


def _close(a: float, b: float, eps: float = 1e-9) -> bool:
    return abs(a - b) <= eps


# --------------------------------------------------------------------------- #
# Membership functions
# --------------------------------------------------------------------------- #
def test_trapmf_shape():
    # Outside the support -> 0, on the flat top -> 1, on the edges -> ramp.
    assert _close(trapmf(-1.0, 0, 1, 2, 3), 0.0)
    assert _close(trapmf(0.0, 0, 1, 2, 3), 0.0)
    assert _close(trapmf(0.5, 0, 1, 2, 3), 0.5)
    assert _close(trapmf(1.5, 0, 1, 2, 3), 1.0)
    assert _close(trapmf(2.5, 0, 1, 2, 3), 0.5)
    assert _close(trapmf(3.0, 0, 1, 2, 3), 0.0)
    assert _close(trapmf(4.0, 0, 1, 2, 3), 0.0)


def test_triangle_apex_and_feet():
    t = tri("T", -1.0, 0.0, 1.0)
    assert _close(t.membership(0.0), 1.0)
    assert _close(t.membership(-0.5), 0.5)
    assert _close(t.membership(0.5), 0.5)
    assert _close(t.membership(-1.0), 0.0)
    assert _close(t.membership(1.0), 0.0)


def test_shoulders_saturate():
    left = shoulder_left("L", 0.0, 2.0)   # 1 for x <= 0, ramp to 0 at 2
    assert _close(left.membership(-100.0), 1.0)
    assert _close(left.membership(0.0), 1.0)
    assert _close(left.membership(1.0), 0.5)
    assert _close(left.membership(2.0), 0.0)

    right = shoulder_right("R", 0.0, 2.0)  # 0 at 0, 1 for x >= 2
    assert _close(right.membership(-100.0), 0.0)
    assert _close(right.membership(0.0), 0.0)
    assert _close(right.membership(1.0), 0.5)
    assert _close(right.membership(100.0), 1.0)


# --------------------------------------------------------------------------- #
# Inference
# --------------------------------------------------------------------------- #
def test_no_rule_fires_returns_midpoint():
    ctrl = FuzzyController(samples=101)
    inp = Variable("x", -10.0, 10.0).add(tri("HI", 5.0, 8.0, 11.0))
    out = Variable("y", -50.0, 50.0).add(tri("BIG", 40.0, 45.0, 50.0))
    ctrl.add_input(inp)
    ctrl.set_output(out)
    ctrl.add_rule([("x", "HI")], "BIG")
    # x = -10 has zero membership in HI, so nothing fires -> universe midpoint.
    assert _close(ctrl.evaluate(x=-10.0), 0.0)


def test_controller_sign_and_symmetry():
    ctrl = build_temperature_controller()
    # Far too cold -> strong heating; far too hot -> strong cooling.
    hot = ctrl.evaluate(error=15.0, d_error=0.0)
    cold = ctrl.evaluate(error=-15.0, d_error=0.0)
    assert hot > 50.0
    assert cold < -50.0
    # The rule base is symmetric, so opposite inputs give opposite outputs.
    assert _close(hot, -cold, eps=1e-6)
    # On target and steady -> roughly zero command.
    assert _close(ctrl.evaluate(error=0.0, d_error=0.0), 0.0, eps=1e-6)


def test_controller_monotonic_in_error():
    ctrl = build_temperature_controller()
    last = -1e9
    for e in range(-15, 16):
        u = ctrl.evaluate(error=float(e), d_error=0.0)
        assert u >= last - 1e-9, f"power not non-decreasing at error={e}"
        last = u


def test_derivative_adds_damping():
    ctrl = build_temperature_controller()
    # Same error, but error growing (de>0) should command more power than error
    # shrinking (de<0) -- that is the derivative/damping action.
    more = ctrl.evaluate(error=5.0, d_error=4.0)
    less = ctrl.evaluate(error=5.0, d_error=-4.0)
    assert more > less


# --------------------------------------------------------------------------- #
# Stateful controller wrapper
# --------------------------------------------------------------------------- #
def test_temperature_controller_tracks_derivative():
    ctrl = TemperatureController()
    # First step: no history, so d_error must be 0.
    r0 = ctrl.step(setpoint=60.0, measurement=20.0)
    assert _close(r0.error, 40.0)
    assert _close(r0.d_error, 0.0)
    # Second step: d_error is the change in error since the previous step.
    r1 = ctrl.step(setpoint=60.0, measurement=25.0)
    assert _close(r1.error, 35.0)
    assert _close(r1.d_error, -5.0)
    # The wrapper must agree with the underlying engine for the same inputs.
    engine = build_temperature_controller()
    assert _close(r1.power, engine.evaluate(error=35.0, d_error=-5.0))


def test_reset_clears_history():
    ctrl = TemperatureController()
    ctrl.step(60.0, 20.0)
    ctrl.step(60.0, 25.0)
    ctrl.reset()
    # After reset the next step again has no history -> d_error 0.
    r = ctrl.step(60.0, 30.0)
    assert _close(r.d_error, 0.0)


# --------------------------------------------------------------------------- #
# Closed loop
# --------------------------------------------------------------------------- #
def test_closed_loop_reaches_setpoint():
    rows = simulate(TemperatureController(), ThermalPlant(), setpoint_at, steps=60)
    # End of phase 1 (set-point 60): within the expected PD steady-state offset.
    phase1_end = rows[29]
    assert abs(phase1_end["temp"] - 60.0) < 3.0
    # End of phase 2 (set-point 40): closer, smaller load -> smaller offset.
    phase2_end = rows[-1]
    assert abs(phase2_end["temp"] - 40.0) < 1.5


def test_simulate_empty_is_safe():
    plant = ThermalPlant()
    rows = simulate(TemperatureController(), plant, setpoint_at, steps=0)
    assert rows == []
    assert _close(plant.T, plant.T_amb)  # no steps -> still at ambient


# --------------------------------------------------------------------------- #
# Tiny test runner so the file works without pytest.
# --------------------------------------------------------------------------- #
def _run() -> int:
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    failed = 0
    for t in tests:
        try:
            t()
            print(f"PASS  {t.__name__}")
        except AssertionError as exc:
            failed += 1
            print(f"FAIL  {t.__name__}: {exc}")
    print(f"\n{len(tests) - failed}/{len(tests)} tests passed")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(_run())
