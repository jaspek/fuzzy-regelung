/*
 * plant.c -- first-order thermal plant model (see plant.h).
 */
#include "plant.h"

ThermalPlant plant_make(void)
{
    ThermalPlant p;
    p.T_amb = 20.0;   /* ambient temperature            [degC]   */
    p.C     = 45.0;   /* thermal capacitance            [J/degC] */
    p.U     = 0.6;    /* heat-loss coefficient          [W/degC] */
    p.gain  = 2.0;    /* actuator gain                  [W/%]    */
    p.dt    = 1.0;    /* time step                      [s]      */
    p.T     = p.T_amb;
    return p;
}

double plant_step(ThermalPlant *p, double power)
{
    p->T += (p->dt / p->C) * (p->gain * power - p->U * (p->T - p->T_amb));
    return p->T;
}
