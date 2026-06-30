/*
 * fuzzy.h -- A small, dependency-free Mamdani fuzzy inference engine.
 *
 * The engine is deliberately tiny and uses only fixed-size arrays so that it
 * can run on a microcontroller without a heap.  It supports:
 *
 *   - Trapezoidal membership functions (triangles and shoulders are special
 *     cases, see fz_tri / fz_trap / fz_shoulder helpers below).
 *   - Rules whose antecedents are combined with AND (= min), which is all the
 *     classic FAM (Fuzzy Associative Memory) rule matrices need.
 *   - Mamdani implication (min) and aggregation (max).
 *   - Centroid ("centre of gravity") defuzzification computed by sampling the
 *     output universe.
 *
 * See controller.c for a complete worked example (a heating controller).
 */
#ifndef FUZZY_H
#define FUZZY_H

/* Compile-time capacity limits.  Bump these if you need bigger systems; they
 * only affect the size of the statically allocated structs. */
#define FZ_MAX_TERMS 8   /* linguistic terms per variable (NB, NS, ZE, ...) */
#define FZ_MAX_INPUTS 4  /* input variables                                  */
#define FZ_MAX_ANTE 4    /* antecedent clauses per rule                      */
#define FZ_MAX_RULES 64  /* rules in the rule base                           */

/* A sentinel that is far outside any sensible universe of discourse.  Use it
 * to build "shoulder" membership functions that saturate at 1 towards +/-inf
 * (see fz_shoulder_left / fz_shoulder_right). */
#define FZ_INF 1.0e9

/* A single linguistic term, described by a trapezoid with corners a<=b<=c<=d.
 * A triangle is the degenerate case b==c. */
typedef struct {
    const char *name;
    double a, b, c, d;
} FzTerm;

/* A fuzzy variable: a named universe [min, max] partitioned into terms. */
typedef struct {
    const char *name;
    double min, max;
    FzTerm terms[FZ_MAX_TERMS];
    int n_terms;
} FzVar;

/* One antecedent clause "input[var] IS terms[term]". */
typedef struct {
    int var;   /* index into FzSystem.inputs                 */
    int term;  /* index into that input variable's terms      */
} FzClause;

/* A rule:  IF (clause AND clause AND ...) THEN output IS terms[out_term]. */
typedef struct {
    FzClause antecedents[FZ_MAX_ANTE];
    int n_ante;
    int out_term;  /* index into the output variable's terms */
    double weight; /* rule weight in [0, 1], usually 1.0     */
} FzRule;

/* A complete fuzzy system: input variables, one output variable, a rule base
 * and the defuzzification resolution. */
typedef struct {
    FzVar inputs[FZ_MAX_INPUTS];
    int n_inputs;
    FzVar output;
    FzRule rules[FZ_MAX_RULES];
    int n_rules;
    int samples;   /* number of samples used for centroid defuzzification */
} FzSystem;

/* ---- Membership function evaluation -------------------------------------- */

/* Trapezoidal membership grade of x, corners a<=b<=c<=d.  Handles triangles
 * (b==c) and shoulders (via FZ_INF sentinels) correctly. */
double fz_trapmf(double x, double a, double b, double c, double d);

/* Membership grade of x in a given term. */
double fz_term_membership(const FzTerm *t, double x);

/* ---- Term constructors (convenience) ------------------------------------- */

FzTerm fz_trap(const char *name, double a, double b, double c, double d);
FzTerm fz_tri(const char *name, double a, double b, double c);
FzTerm fz_shoulder_left(const char *name, double c, double d);   /* 1 for x<=c */
FzTerm fz_shoulder_right(const char *name, double a, double b);  /* 1 for x>=b */

/* ---- Inference ----------------------------------------------------------- */

/*
 * Run one Mamdani inference pass.
 *
 *   sys     the fuzzy system
 *   inputs  array of sys->n_inputs crisp input values
 *
 * Returns the crisp (defuzzified) output value.  If no rule fires at all the
 * function returns the midpoint of the output universe.  (The same midpoint is
 * returned in the degenerate case where rules fire but `samples` is so coarse
 * that every fired consequent falls between grid points; pick `samples` fine
 * enough that each output term spans several samples.)
 */
double fz_eval(const FzSystem *sys, const double *inputs);

#endif /* FUZZY_H */
