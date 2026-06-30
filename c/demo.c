/*
 * demo.c -- wires the reusable controller and plant together into a closed
 * loop and prints the trace.  This is the only file with a `main`; the
 * controller (temp_controller.c) and engine (fuzzy.c) carry no I/O and can be
 * reused unchanged in any project.
 *
 * Build & run:   make run
 */
#include <stdio.h>

#include "temp_controller.h"
#include "plant.h"

int main(void)
{
    TempController ctrl;
    temp_controller_init(&ctrl);

    ThermalPlant plant = plant_make();
    const int steps = 60;

    printf("step  time   set  temp    error  d_error   power\n");
    printf("------------------------------------------------\n");
    for (int k = 0; k < steps; ++k) {
        /* Setpoint profile: heat to 60 degC, then (at k=30) drop to 40 to show
         * the controller commanding cooling (negative power). */
        double setpoint = (k < 30) ? 60.0 : 40.0;

        TempControlResult r = temp_controller_step(&ctrl, setpoint, plant.T);

        printf("%4d  %4.0f  %5.1f  %5.2f  %6.2f  %7.2f  %6.2f\n",
               k, k * plant.dt, setpoint, plant.T, r.error, r.d_error, r.power);

        plant_step(&plant, r.power);
    }

    printf("------------------------------------------------\n");
    printf("final temperature: %.2f degC (set-point 40.0)\n", plant.T);
    return 0;
}
