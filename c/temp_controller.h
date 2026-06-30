/*
 * temp_controller.h -- a reusable fuzzy PD temperature controller.
 *
 * This is a thin, self-contained layer built on the generic engine in
 * fuzzy.h.  It is deliberately decoupled from any plant, any I/O and any
 * `main`, so you can drop these two files (plus fuzzy.c/fuzzy.h) into any
 * project and use the controller from your own control loop:
 *
 *     TempController ctrl;
 *     temp_controller_init(&ctrl);
 *     for (;;) {
 *         double temp  = read_sensor();
 *         double power = temp_controller_step(&ctrl, setpoint, temp).power;
 *         drive_actuator(power);   // power in [-100, 100], <0 = cool
 *     }
 *
 * The controller keeps the small amount of state it needs (the previous error,
 * for the derivative term) inside the TempController struct, so it is
 * re-entrant: use as many independent instances as you like.
 *
 *   Inputs : error    e  = setpoint - measurement
 *            d_error  de = e(k) - e(k-1)   (computed internally)
 *   Output : power    in [-100, 100]   (negative = cool, positive = heat)
 */
#ifndef TEMP_CONTROLLER_H
#define TEMP_CONTROLLER_H

#include "fuzzy.h"

/* Result of one control step (so callers can log the internals if they want). */
typedef struct {
    double power;    /* commanded power, [-100, 100]            */
    double error;    /* setpoint - measurement                  */
    double d_error;  /* change in error since the previous step */
} TempControlResult;

/* A controller instance: the fuzzy system plus the derivative state. */
typedef struct {
    FzSystem sys;
    double prev_error;
    int initialized;
} TempController;

/* Configure a controller instance (builds the fuzzy system, clears state). */
void temp_controller_init(TempController *c);

/* Run one control step: feed the current setpoint and measurement, get back
 * the commanded power (and the error / d_error used to produce it). */
TempControlResult temp_controller_step(TempController *c,
                                       double setpoint, double measurement);

/* Reset only the derivative state (e.g. after a long pause) without rebuilding
 * the fuzzy system. */
void temp_controller_reset(TempController *c);

#endif /* TEMP_CONTROLLER_H */
