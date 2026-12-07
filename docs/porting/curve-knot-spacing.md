# Knot spacing refinement

`BSplineCurve.DampenKnotSpacing` bounds the ratio of consecutive nonempty
knot span widths in the active parameter domain. It walks left to right
and splits a span at the midpoint when it exceeds the requested ratio
with either neighbor. Later passes revisit the widths affected by the
insertion. Existing knot copies and the active domain are preserved.

The method inserts one copy of each midpoint by default. A multiplicity
up to degree plus one is supported. With full multiplicity, both sides
of the new knot still evaluate to their original position and derivative.
An already compliant curve, zero new multiplicity, or an infinite ratio
returns the original instance. An unrepresentable midpoint or a result
exceeding the supported array size produces an arithmetic error. For ratios
below two, a preflight checks adjacent spans and can detect when necessary
subdivisions already imply too many knots.
