# Python implementation

The `fuzzyreg` package: a Mamdani fuzzy inference engine and a worked
temperature controller, split into reusable modules. The package uses **only
the standard library**; `matplotlib` is needed *only* for the optional
`--plot` flag.

## Layout (three layers)

| layer | module | what it is |
|-------|--------|------------|
| 1 — engine | `fuzzyreg/engine.py` | the Mamdani engine: `trapmf`, `Term`, `Variable`, `Rule`, `FuzzyController` |
| 2 — controller | `fuzzyreg/temp_controller.py` | `TemperatureController` (stateful `step()`), `build_temperature_controller()`, `ControlResult` |
| 3 — demo | `fuzzyreg/plant.py` | `ThermalPlant` model |
| 3 — demo | `fuzzyreg/simulation.py` | `simulate()`, a generic closed-loop runner |
| — | `demo.py` | CLI: prints the trace, optional `--plot` |
| — | `test_fuzzy.py` | test suite (runs with or without pytest) |

## Run

```sh
python3 demo.py            # print the table
python3 demo.py --plot     # also write fuzzy_response.png  (needs matplotlib)
python3 test_fuzzy.py      # run the tests (no dependencies)
```

## Install it (use the package anywhere)

```sh
pip install -e .            # editable install from this directory
pip install -e .[plot]      # also pull in matplotlib for plotting
```

After that, `import fuzzyreg` works from any directory or project:

```python
from fuzzyreg import TemperatureController

ctrl = TemperatureController()
while True:
    temp = read_sensor()
    power = ctrl.step(setpoint, temp).power   # power in [-100, 100], <0 = cool
    drive_actuator(power)
```

`step()` returns a `ControlResult(power, error, d_error)`; call `ctrl.reset()`
to clear the derivative state after a pause.

## Use the bare engine for a different system

`fuzzyreg.engine` is independent of the temperature controller:

```python
from fuzzyreg import FuzzyController, Variable, tri, shoulder_left, shoulder_right

ctrl = FuzzyController(samples=401)

err = Variable("error", -20, 20)
err.add(shoulder_left("NB", -12, -4))
err.add(tri("ZE", -4, 0, 4))
err.add(shoulder_right("PB", 4, 12))
ctrl.add_input(err)

out = Variable("power", -100, 100)
out.add(tri("ZE", -25, 0, 25))
out.add(shoulder_right("PB", 40, 80))
ctrl.set_output(out)

ctrl.add_rule([("error", "PB")], "PB")   # IF error is PB THEN power is PB
ctrl.add_rule([("error", "ZE")], "ZE")

power = ctrl.evaluate(error=8.0)         # crisp, defuzzified output
```

`samples` is the number of points used for centroid defuzzification; it is set
to `401` to match the C engine so the two implementations agree numerically.
