# Distance-based curve knot insertion

`BSplineCurve.InsertKnotsByDistance(distance)` and
`HomogeneousBSplineCurve.InsertKnotsByDistance(distance)` return the same
parameterized curve with extra knots. A request that adds no knots returns
the input instance. The active parameter interval, degree, and existing
knot multiplicities are preserved.

For each active knot span at least `1e-6` parameter units wide, the
algorithm samples eleven equally spaced parameters and sums the lengths of
the ten consecutive chords. It inserts `floor(estimatedLength / distance)`
new knots at equally spaced interior parameters. The distance is a model-space
target. Nonuniform parameterization can place adjacent samples farther apart.
An exact integer estimate-to-distance ratio still generates that many
insertions, so a linear span of length eight with distance two gets four knots.

The managed API requires a finite positive distance and enough representable
interior parameters. It samples the left endpoint from the right and the
right endpoint from the left. At a full knot break each span contributes its
own one-sided geometry. A homogeneous span must have a defined projection
throughout, even if the chord grid misses a singularity. Exterior knots on
unclamped curves are carried through refinement.
