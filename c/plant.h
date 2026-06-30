/*
 * plant.h -- a first-order thermal plant model, used by the demo.
 *
 * This is intentionally separate from the controller: it models "the thing
 * being controlled" so the demo can run a closed loop without any real
 * hardware.  It is not needed at all when you deploy the controller against a
 * real plant.
 *
 *     T(k+1) = T(k) + (dt/C) * (gain*power - U*(T(k) - T_amb))
 *
 * Steady state for constant power:  T = T_amb + gain*power/U.
 */
#ifndef PLANT_H
#define PLANT_H

typedef struct {
    double T_amb;  /* ambient temperature            [degC]   */
    double C;      /* thermal capacitance            [J/degC] */
    double U;      /* heat-loss coefficient          [W/degC] */
    double gain;   /* actuator gain                  [W/%]    */
    double dt;     /* time step                      [s]      */
    double T;      /* current temperature                     */
} ThermalPlant;

/* A plant with the demo's default parameters, starting at ambient. */
ThermalPlant plant_make(void);

/* Advance the plant one time step under the given power command; returns the
 * new temperature. */
double plant_step(ThermalPlant *p, double power);

#endif /* PLANT_H */
