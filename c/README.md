# C implementation

A tiny Mamdani fuzzy inference engine and a worked temperature-controller
example. No dependencies beyond the C standard library, **no dynamic
allocation** — suitable for small embedded targets.

## Files

| file | what it is |
|------|------------|
| `fuzzy.h`      | engine API (membership functions, variables, rules, `fz_eval`) |
| `fuzzy.c`      | the Mamdani engine: fuzzify → rules (min) → aggregate (max) → centroid |
| `controller.c` | builds the fuzzy PD temperature controller and simulates a thermal plant (`main`) |
| `Makefile`     | build / run / test |

## Build & run

```sh
make          # build ./fuzzyctl
make run      # build and run the simulation
make test     # smoke test: did the loop settle near the set-point?
make clean    # remove build artefacts
```

Or without make:

```sh
cc -std=c99 -O2 -Wall -Wextra fuzzy.c controller.c -o fuzzyctl -lm
./fuzzyctl
```

## Using the engine in your own code

Everything is fixed-size structs, so you just declare an `FzSystem`, fill in the
variables/terms/rules and call `fz_eval`:

```c
#include "fuzzy.h"

FzSystem sys;
/* ... configure sys.inputs, sys.output, sys.rules (see controller.c) ... */

double inputs[2] = { error, d_error };
double power = fz_eval(&sys, inputs);   /* crisp, defuzzified output */
```

The capacity limits (`FZ_MAX_TERMS`, `FZ_MAX_RULES`, …) are compile-time
`#define`s in `fuzzy.h`; raise them if you need bigger systems.

## Porting to a microcontroller

`fuzzy.c` calls nothing but basic arithmetic — no `malloc`, no `printf`, no
floating-point library beyond `+ - * /` and comparisons. Compile it for your
target, keep your `FzSystem` in flash/`const`, and call `fz_eval` from your
control loop. (`controller.c` is just the demo harness — you typically replace
its `main` with your real I/O.)
