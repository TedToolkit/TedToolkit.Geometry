# Arc-length reparameterization

`BSplineCurve.ReparameterizeByArcLength(relativeTolerance)` and the
corresponding `HomogeneousBSplineCurve` method set the active start to
zero. Each section's new parameter width is its measured arc length.
Interior knots with multiplicity at least the degree separate the sections.
Within a section every knot follows the same affine map. Local speed
can still vary.

The control net, weights, degree, and knot multiplicities are preserved.
At corresponding parameters in a section, the `n`th derivative is
multiplied by `(oldWidth / newWidth)^n`. Either side of a section boundary
uses its own scale. Full breaks retain both one-sided values and contribute
their piece lengths without a positional jump. On unclamped curves, each
set of exterior knots follows the affine map of the nearest section.

The managed relative integration tolerance defaults to `1e-8`, as in
`GetArcLength`. The pinned SMLib wrapper uses `1e-3`. A stationary span
inside a section with positive length keeps its share of the parameter
interval. A zero-length section would collapse its knots. The managed
method throws `ArithmeticException` in that case, when a section cannot be
projected, or when the new parameter grid cannot keep distinct knots ordered.
