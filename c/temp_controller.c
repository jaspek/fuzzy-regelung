/*
 * temp_controller.c -- builds the fuzzy PD temperature controller.
 *
 * The rule base is the standard "diagonal" FAM matrix of a fuzzy PD
 * controller: the commanded power grows with error + d_error.  error gives the
 * proportional action and d_error the derivative (damping) action.
 *
 *           de = N      de = ZE     de = P
 *   e = NB  | NB    |   NB      |   NS    |
 *   e = NS  | NB    |   NS      |   ZE    |
 *   e = ZE  | NS    |   ZE      |   PS    |
 *   e = PS  | ZE    |   PS      |   PB    |
 *   e = PB  | PS    |   PB      |   PB    |
 */
#include "temp_controller.h"

/* Term indices, kept in enums so the rule construction reads like the matrix. */
enum { E_NB, E_NS, E_ZE, E_PS, E_PB };   /* error terms   */
enum { DE_N, DE_ZE, DE_P };              /* d_error terms */
enum { U_NB, U_NS, U_ZE, U_PS, U_PB };   /* power terms   */
enum { IN_ERROR, IN_DERROR };            /* input variable indices */

void temp_controller_init(TempController *c)
{
    FzSystem *sys = &c->sys;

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

    temp_controller_reset(c);
}

void temp_controller_reset(TempController *c)
{
    c->prev_error = 0.0;
    c->initialized = 0;
}

TempControlResult temp_controller_step(TempController *c,
                                       double setpoint, double measurement)
{
    TempControlResult out;
    out.error = setpoint - measurement;

    /* On the very first step there is no previous error, so d_error is 0. */
    if (!c->initialized) {
        c->prev_error = out.error;
        c->initialized = 1;
    }
    out.d_error = out.error - c->prev_error;
    c->prev_error = out.error;

    double inputs[2] = { out.error, out.d_error };
    out.power = fz_eval(&c->sys, inputs);
    return out;
}
