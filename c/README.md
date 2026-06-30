# C implementation

A tiny Mamdani fuzzy inference engine and a worked temperature controller,
split into reusable layers. No dependencies beyond the C standard library
(not even libm), **no dynamic allocation** — suitable for small embedded
targets.

## Files (three layers)

| layer | file | what it is |
|-------|------|------------|
| 1 — engine | `fuzzy.h` / `fuzzy.c` | generic Mamdani engine: fuzzify → rules (min) → aggregate (max) → centroid. Drop these two files into any project. |
| 2 — controller | `temp_controller.h` / `temp_controller.c` | the fuzzy PD temperature controller, with a `step()` that manages the derivative state. **No I/O, no `main`.** |
| 3 — demo | `plant.h` / `plant.c` | a first-order thermal plant model (the thing being controlled) |
| 3 — demo | `demo.c` | wires controller + plant into a closed loop and prints the trace (the only file with `main`) |

## Build & run

```sh
make          # build ./fuzzyctl
make run      # build and run the simulation
make test     # smoke test: did the loop settle near the set-point?
make clean    # remove build artefacts
```

Or without make:

```sh
cc -std=c99 -O2 -Wall -Wextra fuzzy.c temp_controller.c plant.c demo.c -o fuzzyctl
./fuzzyctl
```

## Use the controller in your own project

Copy `fuzzy.{c,h}` and `temp_controller.{c,h}` into your project. The
controller keeps its own state, so wire it straight into your control loop:

```c
#include "temp_controller.h"

TempController ctrl;
temp_controller_init(&ctrl);

for (;;) {
    double temp  = read_sensor();
    double power = temp_controller_step(&ctrl, setpoint, temp).power;
    drive_actuator(power);          /* power in [-100, 100], <0 = cool */
}
```

`temp_controller_step` returns a `TempControlResult { power, error, d_error }`
so you can log the internals; call `temp_controller_reset` to clear the
derivative state after a pause.

## Use the bare engine for a different system

`fuzzy.{c,h}` is independent of the temperature controller. Declare an
`FzSystem`, fill in the variables/terms/rules and call `fz_eval`
(see `temp_controller.c` for the pattern):

```c
#include "fuzzy.h"

FzSystem sys;
/* ... configure sys.inputs, sys.output, sys.rules ... */

double inputs[2] = { error, d_error };
double power = fz_eval(&sys, inputs);   /* crisp, defuzzified output */
```

The capacity limits (`FZ_MAX_TERMS`, `FZ_MAX_RULES`, …) are compile-time
`#define`s in `fuzzy.h`; raise them for bigger systems. `fz_eval` clamps to
these limits and ignores out-of-range indices, so a malformed rule base can
never make it read or write out of bounds.

## Porting to a microcontroller

`fuzzy.c` and `temp_controller.c` call nothing but basic arithmetic — no
`malloc`, no `printf`, no math library. Compile them for your target, keep your
`TempController` in RAM (or the `FzSystem` in flash/`const`), and call
`temp_controller_step` from your control loop. `plant.c` and `demo.c` are just
the simulation harness; you replace them with your real sensor/actuator I/O.
