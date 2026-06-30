# Python implementation

A Mamdani fuzzy inference engine and a worked temperature-controller example.
The engine, controller, demo and tests use **only the standard library**;
`matplotlib` is needed *only* for the optional `--plot` flag.

## Files

| file | what it is |
|------|------------|
| `fuzzy.py`        | the Mamdani engine: `trapmf`, `Term`, `Variable`, `Rule`, `FuzzyController` |
| `controller.py`   | builds the fuzzy PD temperature controller + `ThermalPlant` + `simulate()` |
| `demo.py`         | prints the step-by-step trace; `--plot` saves a response curve |
| `test_fuzzy.py`   | test suite (runs with or without pytest) |
| `requirements.txt`| `matplotlib`, only for `--plot` |

## Run

```sh
python3 demo.py            # print the table
python3 demo.py --plot     # also write fuzzy_response.png  (needs matplotlib)
python3 test_fuzzy.py      # run the tests (no dependencies)
```

Optional, for plotting:

```sh
pip install -r requirements.txt
```

## Using the engine in your own code

The API is name-based:

```python
from fuzzy import FuzzyController, Variable, tri, shoulder_left, shoulder_right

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
