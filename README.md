# fuzzy-regelung — a fuzzy logic controller in C and Python

A small, well-documented **fuzzy controller** (German: *Fuzzy-Regelung*)
implemented **twice** — once in portable C and once in pure Python — using the
exact same maths, so the two programs produce **byte-for-byte identical**
output.

The worked example is a classic **two-input fuzzy PD controller** that holds a
simulated heater/cooler at a target temperature.

![Closed-loop response](docs/fuzzy_response.png)

*The controller heats up to the 60 °C set-point, then (at t = 30 s) the
set-point drops to 40 °C and it commands cooling — all from 15 linguistic
"if … then …" rules.*

---

## Why both C and Python? (you weren't sure C was the right pick — it is)

They play to different strengths, and it's genuinely useful to have both:

| | **C** | **Python** |
|---|---|---|
| Best for | running the controller on the **real hardware** | **designing, tuning & visualising** it |
| Typical home | microcontrollers / PLCs / RTOS (no heap, hard real-time) | a laptop, a Jupyter notebook, plots |
| In this repo | `c/fuzzy.c` does zero dynamic allocation — drop it on an MCU | `python/demo.py --plot` draws the response curve |

So C is actually an *excellent* choice for a fuzzy controller — most fuzzy
controllers in the wild are deployed in C on embedded targets. Python is the
ideal companion for prototyping and seeing what the controller does. This repo
keeps both in lock-step so you can prototype in Python and ship in C with
confidence that they behave the same.

---

## Quick start

### C

```sh
cd c
make run        # build and run the simulation
make test       # smoke test: did the loop settle near the set-point?
```

### Python

```sh
cd python
python3 demo.py             # print the step-by-step table
python3 demo.py --plot      # also save docs-style plot to fuzzy_response.png
python3 test_fuzzy.py       # run the test suite (no dependencies)
pip install -e .            # optional: install the fuzzyreg package "anywhere"
```

### Prove they're identical

```sh
( cd c && make -s run ) > /tmp/c.txt
( cd python && python3 demo.py ) > /tmp/py.txt
diff /tmp/c.txt /tmp/py.txt && echo "identical ✓"
```

---

## What is a fuzzy controller?

A normal (crisp) controller works with exact numbers. A **fuzzy** controller
works with *linguistic* notions like "a bit too cold" or "warming up fast",
which is closer to how a human operator reasons. It turns a handful of plain
"if … then …" rules into a smooth control surface — no differential equations,
no plant model required.

Every Mamdani fuzzy controller has the same four stages:

```
crisp inputs ─▶ 1. FUZZIFY ─▶ 2. EVALUATE RULES ─▶ 3. AGGREGATE ─▶ 4. DEFUZZIFY ─▶ crisp output
                (how true is    (AND = min,           (combine all     (centre of
                 each term?)     THEN clips output)    rule outputs)     gravity)
```

1. **Fuzzify** — measure how strongly each input belongs to each *linguistic
   term*. The membership functions here are triangles and trapezoids (the
   `tri` / `trap` / `shoulder_*` helpers).
2. **Evaluate rules** — for each rule, combine its conditions with `AND`
   (= take the minimum membership). That firing strength clips the rule's
   output term (Mamdani implication = minimum).
3. **Aggregate** — overlay all the clipped output shapes (take the maximum).
4. **Defuzzify** — collapse that aggregated shape back to a single number using
   the **centroid** (centre of gravity).

### This example's variables

**Inputs**

- `error  = set-point − temperature`  — *how far off are we?*  → terms `NB NS ZE PS PB`
- `d_error = error(k) − error(k−1)`    — *which way and how fast?* → terms `N ZE P`

**Output**

- `power ∈ [−100, 100]` — heater/cooler command (negative = cool) → terms `NB NS ZE PS PB`

(`NB` = negative big, `NS` = negative small, `ZE` = zero, `PS` = positive
small, `PB` = positive big.)

### The rule base (a "FAM" matrix)

This is the standard *diagonal* rule matrix of a fuzzy **PD** controller: the
commanded power grows with `error + d_error`. The `error` part is the
proportional action; the `d_error` part is the derivative (damping) action that
stops it overshooting.

|              | `d_error = N` | `d_error = ZE` | `d_error = P` |
|--------------|:-------------:|:--------------:|:-------------:|
| `error = NB` |     NB        |      NB        |     NS        |
| `error = NS` |     NB        |      NS        |     ZE        |
| `error = ZE` |     NS        |      ZE        |     PS        |
| `error = PS` |     ZE        |      PS        |     PB        |
| `error = PB` |     PS        |      PB        |     PB        |

Read the top-left cell as: *"IF error is negative-big AND d_error is negative
THEN power is negative-big"* (way too hot and getting hotter → cool as hard as
you can).

### A note on the steady-state offset

Watch the plot: the temperature settles a degree or two **below** each
set-point and stays there. That small permanent offset is the textbook
signature of a **P/PD** controller — it needs a non-zero error to produce the
power that balances the heat loss. Adding integral action (a fuzzy **PI/PID**
controller, e.g. by feeding the *integral* of the error as a third input) would
drive the offset to zero. It's left out here to keep the example focused.

---

## Modular by design — three reusable layers

Both implementations are split into the same three layers so you can take only
what you need:

| Layer | C | Python | Reuse it when… |
|-------|---|--------|----------------|
| **1. Generic engine** | `fuzzy.c` / `fuzzy.h` | `fuzzyreg/engine.py` | you want a Mamdani engine for *any* fuzzy system |
| **2. The controller** | `temp_controller.c` / `.h` | `fuzzyreg/temp_controller.py` | you want a ready-made fuzzy PD controller with a `step()` loop |
| **3. Plant + demo** | `plant.{c,h}`, `demo.c` | `fuzzyreg/plant.py`, `simulation.py`, `demo.py` | only for the example / simulation |

The controller carries **no I/O and no `main`/`__main__`**, and keeps its own
derivative state, so you drop it straight into a real control loop:

```c
/* C */
TempController ctrl;
temp_controller_init(&ctrl);
for (;;) {
    double power = temp_controller_step(&ctrl, setpoint, read_sensor()).power;
    drive_actuator(power);   /* power in [-100, 100], <0 = cool */
}
```

```python
# Python  (after: pip install -e ./python)
from fuzzyreg import TemperatureController
ctrl = TemperatureController()
while True:
    power = ctrl.step(setpoint, read_sensor()).power
    drive_actuator(power)
```

### Repository layout

```
fuzzy-regelung/
├── README.md            ← you are here
├── LICENSE              ← MIT
├── docs/
│   └── fuzzy_response.png
├── c/
│   ├── fuzzy.{c,h}            ← layer 1: generic Mamdani engine (no malloc, MCU-friendly)
│   ├── temp_controller.{c,h} ← layer 2: the fuzzy PD controller (no I/O)
│   ├── plant.{c,h}           ← layer 3: thermal plant model
│   ├── demo.c                ← layer 3: closed-loop demo (the only file with main)
│   ├── Makefile              ← make / make run / make test / make clean
│   └── README.md
└── python/
    ├── fuzzyreg/             ← the importable, pip-installable package
    │   ├── engine.py         ← layer 1: generic Mamdani engine
    │   ├── temp_controller.py← layer 2: the fuzzy PD controller
    │   ├── plant.py          ← layer 3: thermal plant model
    │   └── simulation.py     ← layer 3: generic closed-loop runner
    ├── demo.py               ← prints the trace, optional --plot
    ├── test_fuzzy.py         ← test suite (stdlib only)
    ├── pyproject.toml        ← `pip install -e .`
    ├── requirements.txt      ← only matplotlib, and only for --plot
    └── README.md
```

## Making it your own

The engine is generic — the temperature controller is just one configuration.
To control something else, build your own variables, membership functions and
rules against the **layer-1 engine**; the engine code (`fuzzy.c` /
`fuzzyreg.engine`) never changes. Use `temp_controller` as a template.

## License

MIT — see [LICENSE](LICENSE).
