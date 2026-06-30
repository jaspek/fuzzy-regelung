#!/usr/bin/env python3
"""Run the fuzzy temperature controller simulation and print the trace.

    python demo.py            # print the step-by-step table
    python demo.py --plot     # also save a plot to fuzzy_response.png
                              # (needs matplotlib: pip install matplotlib)

The printed table is byte-for-byte identical to the C demo's output, so you can
compare the two implementations directly:

    ( cd ../c && make -s run ) > c.txt
    python demo.py            > py.txt
    diff c.txt py.txt         # -> no differences

This script only wires the reusable pieces together; the controller, engine,
plant and simulation runner all live in the importable ``fuzzyreg`` package.
"""
from __future__ import annotations

import sys

from fuzzyreg import TemperatureController, ThermalPlant, simulate


def setpoint_at(step: int) -> float:
    """Set-point profile: heat to 60 degC, then drop to 40 at step 30 to show
    the controller commanding cooling (negative power)."""
    return 60.0 if step < 30 else 40.0


def print_table(rows, final_temp: float) -> None:
    print("step  time   set  temp    error  d_error   power")
    print("------------------------------------------------")
    for r in rows:
        # Same format string as the C printf so the outputs match exactly.
        print(
            "%4d  %4.0f  %5.1f  %5.2f  %6.2f  %7.2f  %6.2f"
            % (r["step"], r["time"], r["setpoint"], r["temp"],
               r["error"], r["d_error"], r["power"])
        )
    print("------------------------------------------------")
    print("final temperature: %.2f degC (set-point 40.0)" % final_temp)


def maybe_plot(rows) -> None:
    try:
        import matplotlib

        matplotlib.use("Agg")  # headless: write a file, don't open a window
        import matplotlib.pyplot as plt
    except ImportError:
        print(
            "\n[--plot] matplotlib is not installed; skipping the plot.\n"
            "         install it with:  pip install matplotlib",
            file=sys.stderr,
        )
        return

    t = [r["time"] for r in rows]
    temp = [r["temp"] for r in rows]
    setp = [r["setpoint"] for r in rows]
    power = [r["power"] for r in rows]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    ax1.plot(t, temp, label="temperature", color="tab:red")
    ax1.plot(t, setp, label="set-point", color="tab:blue", linestyle="--")
    ax1.set_ylabel("temperature [degC]")
    ax1.legend(loc="best")
    ax1.grid(True, alpha=0.3)
    ax1.set_title("Fuzzy temperature controller")

    ax2.plot(t, power, label="power command", color="tab:green")
    ax2.axhline(0.0, color="black", linewidth=0.8)
    ax2.set_ylabel("power [%]")
    ax2.set_xlabel("time [s]")
    ax2.legend(loc="best")
    ax2.grid(True, alpha=0.3)

    fig.tight_layout()
    out = "fuzzy_response.png"
    fig.savefig(out, dpi=110)
    print(f"\nplot written to {out}")


def main(argv) -> int:
    controller = TemperatureController()
    plant = ThermalPlant()
    rows = simulate(controller, plant, setpoint_at, steps=60)
    # After the loop the plant has advanced once past the last printed row,
    # exactly like the C demo, so plant.T is the reported final temperature.
    print_table(rows, plant.T)
    if "--plot" in argv:
        maybe_plot(rows)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
