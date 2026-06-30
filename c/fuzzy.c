/*
 * fuzzy.c -- implementation of the tiny Mamdani fuzzy inference engine.
 *
 * The whole engine is < 150 lines and performs no dynamic allocation, so it is
 * suitable for small embedded targets.  The inference pipeline is the textbook
 * Mamdani one:
 *
 *     fuzzify -> evaluate rules (AND=min, implication=min)
 *             -> aggregate (max) -> defuzzify (centroid)
 *
 * The aggregation and defuzzification are fused: instead of materialising the
 * aggregated output set we walk a fixed grid over the output universe and, at
 * each grid point, take the max over all rules of min(firing_strength,
 * consequent_membership).  The centroid is accumulated on the fly.
 */
#include "fuzzy.h"

double fz_trapmf(double x, double a, double b, double c, double d)
{
    /* Outside the support the grade is 0. */
    if (x <= a || x >= d)
        return 0.0;
    /* On the flat top the grade is 1. */
    if (x >= b && x <= c)
        return 1.0;
    /* Rising edge (a, b).  b > a is guaranteed here because x < b and x > a. */
    if (x < b)
        return (x - a) / (b - a);
    /* Falling edge (c, d).  d > c is guaranteed here because x > c and x < d. */
    return (d - x) / (d - c);
}

double fz_term_membership(const FzTerm *t, double x)
{
    return fz_trapmf(x, t->a, t->b, t->c, t->d);
}

FzTerm fz_trap(const char *name, double a, double b, double c, double d)
{
    FzTerm t;
    t.name = name;
    t.a = a; t.b = b; t.c = c; t.d = d;
    return t;
}

FzTerm fz_tri(const char *name, double a, double b, double c)
{
    return fz_trap(name, a, b, b, c);
}

FzTerm fz_shoulder_left(const char *name, double c, double d)
{
    /* Saturates at 1 for x <= c, ramps down to 0 at d. */
    return fz_trap(name, -FZ_INF, -FZ_INF, c, d);
}

FzTerm fz_shoulder_right(const char *name, double a, double b)
{
    /* Ramps up from 0 at a, saturates at 1 for x >= b. */
    return fz_trap(name, a, b, FZ_INF, FZ_INF);
}

/* Minimum of two doubles. */
static double fz_min(double x, double y) { return x < y ? x : y; }

double fz_eval(const FzSystem *sys, const double *inputs)
{
    /* Clamp the caller-supplied counts to the compile-time capacities so a
     * misconfigured FzSystem can never make us read or write out of bounds. */
    int n_inputs = sys->n_inputs < FZ_MAX_INPUTS ? sys->n_inputs : FZ_MAX_INPUTS;
    int n_rules = sys->n_rules < FZ_MAX_RULES ? sys->n_rules : FZ_MAX_RULES;

    /* 1. Fuzzify: precompute the membership of each crisp input in every term
     *    of its variable.  This avoids recomputing them inside the defuzz
     *    sampling loop below.  The array is zero-initialised so that any term
     *    slot a rule references but that was never fuzzified reads as
     *    membership 0 (the semantically correct "term absent" answer) instead
     *    of indeterminate stack memory. */
    double mu[FZ_MAX_INPUTS][FZ_MAX_TERMS] = {{0}};
    int i, r, s;
    for (i = 0; i < n_inputs; ++i) {
        const FzVar *v = &sys->inputs[i];
        int nt = v->n_terms < FZ_MAX_TERMS ? v->n_terms : FZ_MAX_TERMS;
        int t;
        for (t = 0; t < nt; ++t)
            mu[i][t] = fz_term_membership(&v->terms[t], inputs[i]);
    }

    /* 2. Evaluate each rule's firing strength = weight * min(antecedents).
     *    Out-of-range clause indices contribute membership 0, so a malformed
     *    clause simply prevents its rule from firing rather than misbehaving. */
    double firing[FZ_MAX_RULES];
    for (r = 0; r < n_rules; ++r) {
        const FzRule *rule = &sys->rules[r];
        double strength = 1.0;
        int n_ante = rule->n_ante < FZ_MAX_ANTE ? rule->n_ante : FZ_MAX_ANTE;
        int a;
        for (a = 0; a < n_ante; ++a) {
            const FzClause *cl = &rule->antecedents[a];
            double grade = 0.0;
            if (cl->var >= 0 && cl->var < FZ_MAX_INPUTS &&
                cl->term >= 0 && cl->term < FZ_MAX_TERMS)
                grade = mu[cl->var][cl->term];
            strength = fz_min(strength, grade);
        }
        firing[r] = strength * rule->weight;
    }

    /* 3. Aggregate (max) + 4. defuzzify (centroid), fused over a fixed grid.
     *    The trapezoidal rule (endpoint samples weighted 1/2) is used so the
     *    discrete sum is an unbiased estimate of the continuous centroid even
     *    when the aggregated set has nonzero membership at a universe edge
     *    (as it does for shoulder output terms). */
    const FzVar *out = &sys->output;
    int n = sys->samples;
    if (n < 2)
        n = 2;
    double step = (out->max - out->min) / (double)(n - 1);

    double num = 0.0;  /* sum of w * x * aggregated_membership(x)  */
    double den = 0.0;  /* sum of w *     aggregated_membership(x)  */
    for (s = 0; s < n; ++s) {
        double x = out->min + step * (double)s;
        double w = (s == 0 || s == n - 1) ? 0.5 : 1.0;  /* trapezoidal weight */
        double agg = 0.0;
        for (r = 0; r < n_rules; ++r) {
            int ot = sys->rules[r].out_term;
            if (firing[r] <= 0.0 || ot < 0 || ot >= FZ_MAX_TERMS)
                continue;
            double clipped = fz_min(firing[r], fz_term_membership(&out->terms[ot], x));
            if (clipped > agg)
                agg = clipped;
        }
        num += w * x * agg;
        den += w * agg;
    }

    /* No rule fired anywhere -> fall back to the universe midpoint. */
    if (den <= 0.0)
        return 0.5 * (out->min + out->max);
    return num / den;
}
