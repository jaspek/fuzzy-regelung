"""A small, dependency-free Mamdani fuzzy inference engine.

This is the Python twin of the C engine in ``../c/fuzzy.c`` and implements
exactly the same maths, so both produce (bit-for-bit, modulo floating point)
the same crisp outputs.  The inference pipeline is the textbook Mamdani one::

    fuzzify -> evaluate rules (AND = min, implication = min)
            -> aggregate (max) -> defuzzify (centroid)

The API here is name-based and a little more ergonomic than the index-based C
version; see ``temp_controller.py`` for a complete worked example.

Nothing in this module imports anything outside the standard library, so it
runs on any CPython 3.7+ (the version that introduced ``dataclasses`` and
``from __future__ import annotations``).
"""
from __future__ import annotations

from dataclasses import dataclass, field

# A sentinel far outside any sensible universe, used to build "shoulder"
# membership functions that saturate at 1 towards +/- infinity.
INF = 1.0e9


# --------------------------------------------------------------------------- #
# Membership functions
# --------------------------------------------------------------------------- #
def trapmf(x: float, a: float, b: float, c: float, d: float) -> float:
    """Trapezoidal membership grade of ``x`` for corners ``a <= b <= c <= d``.

    Triangles are the degenerate case ``b == c``; left/right shoulders are
    built by pushing the outer corners to +/- :data:`INF`.
    """
    if x <= a or x >= d:
        return 0.0
    if b <= x <= c:
        return 1.0
    if x < b:               # rising edge; b > a here
        return (x - a) / (b - a)
    return (d - x) / (d - c)  # falling edge; d > c here


@dataclass(frozen=True)
class Term:
    """A linguistic term described by a trapezoid (a triangle if ``b == c``)."""

    name: str
    a: float
    b: float
    c: float
    d: float

    def membership(self, x: float) -> float:
        return trapmf(x, self.a, self.b, self.c, self.d)


# Convenience constructors -------------------------------------------------- #
def trap(name: str, a: float, b: float, c: float, d: float) -> Term:
    return Term(name, a, b, c, d)


def tri(name: str, a: float, b: float, c: float) -> Term:
    """Triangle with feet at ``a``/``c`` and apex at ``b``."""
    return Term(name, a, b, b, c)


def shoulder_left(name: str, c: float, d: float) -> Term:
    """Saturates at 1 for ``x <= c`` and ramps down to 0 at ``d``."""
    return Term(name, -INF, -INF, c, d)


def shoulder_right(name: str, a: float, b: float) -> Term:
    """Ramps up from 0 at ``a`` and saturates at 1 for ``x >= b``."""
    return Term(name, a, b, INF, INF)


# --------------------------------------------------------------------------- #
# Variables, rules and the inference system
# --------------------------------------------------------------------------- #
@dataclass
class Variable:
    """A fuzzy variable: a named universe partitioned into linguistic terms."""

    name: str
    vmin: float
    vmax: float
    terms: dict[str, Term] = field(default_factory=dict)

    def add(self, term: Term) -> "Variable":
        self.terms[term.name] = term
        return self

    def membership(self, term_name: str, x: float) -> float:
        return self.terms[term_name].membership(x)


@dataclass(frozen=True)
class Rule:
    """``IF (var IS term) AND ... THEN output IS consequent`` (weight in [0, 1]).

    ``antecedents`` is a list of ``(variable_name, term_name)`` pairs combined
    with AND (= min).
    """

    antecedents: tuple
    consequent: str
    weight: float = 1.0


class FuzzyController:
    """A Mamdani fuzzy system with several inputs and a single output."""

    def __init__(self, samples: int = 401) -> None:
        self.inputs: dict[str, Variable] = {}
        self.output: Variable | None = None
        self.rules: list[Rule] = []
        # Number of samples used for centroid defuzzification; matches the C
        # engine's default so the two implementations agree numerically.
        self.samples = samples

    # -- model building ----------------------------------------------------- #
    def add_input(self, var: Variable) -> Variable:
        self.inputs[var.name] = var
        return var

    def set_output(self, var: Variable) -> Variable:
        self.output = var
        return var

    def add_rule(self, antecedents, consequent: str, weight: float = 1.0) -> None:
        self.rules.append(Rule(tuple(antecedents), consequent, weight))

    # -- inference ---------------------------------------------------------- #
    def evaluate(self, **crisp_inputs: float) -> float:
        """Run one Mamdani inference pass and return the crisp output.

        Pass the crisp input values as keyword arguments named after the input
        variables, e.g. ``ctrl.evaluate(error=5.0, d_error=-1.0)``.  If no rule
        fires at all the midpoint of the output universe is returned.
        """
        if self.output is None:
            raise ValueError("no output variable configured")

        # 1. Fuzzify: membership of each crisp input in each of its terms.
        mu: dict[tuple, float] = {}
        for name, var in self.inputs.items():
            x = crisp_inputs[name]
            for term_name in var.terms:
                mu[(name, term_name)] = var.membership(term_name, x)

        # 2. Firing strength of each rule = weight * min(antecedent grades).
        firing = []
        for rule in self.rules:
            strength = 1.0
            for var_name, term_name in rule.antecedents:
                grade = mu[(var_name, term_name)]
                if grade < strength:
                    strength = grade
            firing.append(strength * rule.weight)

        # 3. Aggregate (max) + 4. defuzzify (centroid), fused over a grid.
        # The trapezoidal rule (endpoint samples weighted 1/2) is used so the
        # discrete sum is an unbiased estimate of the continuous centroid even
        # when the aggregated set has nonzero membership at a universe edge
        # (as it does for shoulder output terms).  This matches the C engine.
        out = self.output
        n = max(self.samples, 2)
        step = (out.vmax - out.vmin) / (n - 1)

        num = 0.0  # sum of w * x * aggregated_membership(x)
        den = 0.0  # sum of w *     aggregated_membership(x)
        for s in range(n):
            x = out.vmin + step * s
            w = 0.5 if (s == 0 or s == n - 1) else 1.0  # trapezoidal weight
            agg = 0.0
            for rule, fire in zip(self.rules, firing):
                if fire <= 0.0:
                    continue
                clipped = min(fire, out.membership(rule.consequent, x))
                if clipped > agg:
                    agg = clipped
            num += w * x * agg
            den += w * agg

        if den <= 0.0:  # nothing fired -> universe midpoint
            return 0.5 * (out.vmin + out.vmax)
        return num / den
