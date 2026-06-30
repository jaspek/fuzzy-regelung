/*
 * controller.c -- a worked example built on the fuzzy.c engine.
 *
 * It implements a classic two-input fuzzy PD temperature controller and runs
 * it against a simulated first-order thermal plant so you can watch the
 * controller drive the temperature to its set-point.
 *
 *   Inputs : error      e  = set-point - temperature        [degC]
 *            d_error    de = e(k) - e(k-1)  (per step)       [degC/step]
 *   Output : power      u  in [-100, 100]  (negative = cool, positive = heat)
 *
 * The rule base is the standard "diagonal" FAM matrix of a fuzzy PD
 * controller: the commanded power grows with e + de.  Intuitively e gives the
 * proportional action and de the derivative (damping) action.
 *
 *           de = N      de = ZE     de = P
 *   e = NB  | NB    |   NB      |   NS    |
 *   e = NS  | NB    |   NS      |   ZE    |
 *   e = ZE  | NS    |   ZE      |   PS    |
 *   e = PS  | ZE    |   PS      |   PB    |
 *   e = PB  | PS    |   PB      |   PB    |
 *
 * Build & run:   make run     (or: cc -O2 fuzzy.c controller.c -o fuzzyctl)
 */
#include <stdio.h>
#include "fuzzy.h"

/* Term indices, kept in enums so the rule table below reads like the matrix. */
enum { E_NB, E_NS, E_ZE, E_PS, E_PB };       /* error terms      */
enum { DE_N, DE_ZE, DE_P };                  /* d_error terms    */
enum { U_NB, U_NS, U_ZE, U_PS, U_PB };       /* power terms      */
enum { IN_ERROR, IN_DERROR };                /* input variable indices */

/* Build the fuzzy temperature controller into *sys. */
static void build_controller(FzSystem *sys)
{
    /* ---- input 0: error ------------------------------------------------- */
    FzVar *e = &sys->inputs[IN_ERROR];
    e->name = "error";
    e->min = -20.0; e->max = 20.0;
    e->terms[E_NB] = fz_shoulder_left("NB", -12.0, -4.0);
    e->terms[E_NS] = fz_tri("NS", -10.0, -5.0, 0.0);
    e->terms[E_ZE] = fz_tri("ZE",  -4.0,  0.0, 4.0);
    e->terms[E_PS] = fz_tri("PS",   0.0,  5.0, 10.0);
    e->terms[E_PB] = fz_shoulder_right("PB", 4.0, 12.0);
    e->n_terms = 5;

    /* ---- input 1: d_error ---------------------------------------------- */
    FzVar *de = &sys->inputs[IN_DERROR];
    de->name = "d_error";
    de->min = -10.0; de->max = 10.0;
    de->terms[DE_N]  = fz_shoulder_left("N", -4.0, 0.0);
    de->terms[DE_ZE] = fz_tri("ZE", -3.0, 0.0, 3.0);
    de->terms[DE_P]  = fz_shoulder_right("P", 0.0, 4.0);
    de->n_terms = 3;

    sys->n_inputs = 2;

    /* ---- output: power -------------------------------------------------- */
    FzVar *u = &sys->output;
    u->name = "power";
    u->min = -100.0; u->max = 100.0;
    u->terms[U_NB] = fz_shoulder_left("NB", -80.0, -40.0);
    u->terms[U_NS] = fz_tri("NS", -60.0, -30.0, 0.0);
    u->terms[U_ZE] = fz_tri("ZE", -25.0,   0.0, 25.0);
    u->terms[U_PS] = fz_tri("PS",   0.0,  30.0, 60.0);
    u->terms[U_PB] = fz_shoulder_right("PB", 40.0, 80.0);
    u->n_terms = 5;

    /* ---- rule base: out term = saturate(e_centered + de_centered) ------- */
    int n = 0;
    int ei, di;
    for (ei = 0; ei < 5; ++ei) {           /* ei in 0..4  -> centered -2..2 */
        for (di = 0; di < 3; ++di) {       /* di in 0..2  -> centered -1..1 */
            int sum = (ei - 2) + (di - 1);
            if (sum < -2) sum = -2;
            if (sum >  2) sum =  2;
            FzRule *rule = &sys->rules[n++];
            rule->antecedents[0].var = IN_ERROR;  rule->antecedents[0].term = ei;
            rule->antecedents[1].var = IN_DERROR; rule->antecedents[1].term = di;
            rule->n_ante = 2;
            rule->out_term = sum + 2;          /* map -2..2 back to 0..4 */
            rule->weight = 1.0;
        }
    }
    sys->n_rules = n;
    sys->samples = 401;   /* output universe sampled every 0.5 units */
}

int main(void)
{
    FzSystem sys;
    build_controller(&sys);

    /* ---- first-order thermal plant -------------------------------------- *
     *   T(k+1) = T(k) + (dt/C) * (gain*power - U*(T(k) - T_amb))
     * Steady state for constant power: T = T_amb + gain*power/U.            */
    const double T_amb = 20.0;   /* ambient temperature            [degC]   */
    const double C     = 45.0;   /* thermal capacitance            [J/degC] */
    const double U     = 0.6;    /* heat-loss coefficient          [W/degC] */
    const double gain  = 2.0;    /* actuator gain                  [W/%]    */
    const double dt    = 1.0;    /* time step                      [s]      */
    const int    steps = 60;

    double T = T_amb;            /* start at ambient                        */
    double prev_error = 0.0;
    int initialized = 0;

    printf("step  time   set  temp    error  d_error   power\n");
    printf("------------------------------------------------\n");
    for (int k = 0; k < steps; ++k) {
        /* Set-point profile: heat to 60 degC, then (at k=30) drop to 40 to
         * show the controller commanding cooling (negative power). */
        double setpoint = (k < 30) ? 60.0 : 40.0;

        double error = setpoint - T;
        if (!initialized) { prev_error = error; initialized = 1; }
        double d_error = error - prev_error;
        prev_error = error;

        double inputs[2] = { error, d_error };
        double power = fz_eval(&sys, inputs);

        printf("%4d  %4.0f  %5.1f  %5.2f  %6.2f  %7.2f  %6.2f\n",
               k, k * dt, setpoint, T, error, d_error, power);

        /* Advance the plant by one step. */
        T += (dt / C) * (gain * power - U * (T - T_amb));
    }

    printf("------------------------------------------------\n");
    printf("final temperature: %.2f degC (set-point 40.0)\n", T);
    return 0;
}
