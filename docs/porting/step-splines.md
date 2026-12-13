# STEP splines and trims

`StepGeometryRecordReader` reads explicit-knot, Bézier, uniform and
quasi-uniform splines as authored control nets, optional rational weights,
distinct knots with multiplicities, and form, closure, and self-intersection
flags. It coalesces equal consecutive knots by adding their multiplicities.
The control net is in U-major order with V varying fastest. Trimmed curves
retain both lists of selectors, their preference, and their direction.
Rectangular trim records retain the converted corners and sense flags.
Both record types identify the authored basis by its STEP instance ID.

`StepGeometryReader.ReadCurve` and `ReadSurface` expand the knot vectors
when they construct the kernel geometry. A surface with a full-multiplicity
interior knot uses the homogeneous evaluator so each one-sided position
is available. The active domain comes from the control count and degree.
Polyline vertices use their zero-based indices as parameters.

`StepTrimmedCurve` retains both sets of authored endpoint selectors,
their preference, and the direction flag. It resolves the endpoints in
the basis units and evaluates the selected interval. A reversed trim
uses the same increasing interval, reflects its parameter, and chooses
the corresponding one-sided limits. A circle or ellipse can cross its
angular seam. An explicit full-turn trim is preserved even though the
two endpoint locations coincide. Cartesian selectors are resolved using
kernel point queries and the representation's distance uncertainty when
provided.

`StepRectangularTrimmedSurface` keeps both corners and both sense flags.
Its evaluation uses the original surface coordinates, matching SolidCore's
low-level evaluator. The rectangle can later be used during face assembly.
A cylinder or cone uses radians in U and model lengths in V. A sphere or
torus uses radians on both axes. The plane uses model lengths, and spline
parameters are dimensionless.

| Pinned SolidCore regression | Managed evidence |
| --- | --- |
| `bspline_curve_with_knots`, `rational_bspline_curve_is_an_exact_quarter_circle`, `implied_knots_and_repeated_knots` | Explicit and implicit knot layouts, expanded repeated knots, unchanged active domains, control weights, and rational quarter-circle radius. |
| `polyline_and_trimmed_curve` | Polyline evaluation, typed angular parameters and Cartesian selectors in inches and degrees, preferences, compound trims, a reverse seam crossing, an explicit full turn, and one-sided derivative signs at a reversed polyline joint. |
| `bspline_surfaces` | Polynomial and rational bilinear surfaces, inferred knots, asymmetric control and weight grids, one-sided evaluation at a full knot, and round trips through the existing surface record. |
| Rectangular trim in `offset_and_trimmed_surfaces` | Unscaled spline parameters, cylinder angular and length conversions, reversed authored corners, and two nested rectangles. |
| Spline, polyline and trim rows of `hostile_geometry_is_an_error_never_a_panic` and cyclic references | Reject invalid sizes, degrees, multiplicities, weights, surface rows, unresolved trims, invalid orientation flags and recursive definitions. |

Record retains selectors even when they cannot locate an endpoint on
the basis. Convert reports a geometry error when it cannot resolve an
interval. For nested circular or elliptic trims, the Record reader
follows the underlying curve for angular units, matching the pinned
`solidcore-record` reader. The older `solidcore-step` evaluator leaves
these outer trim values in file units.

The [SolidCore capture](../../tests/Reference/step_splines.solidcore.json)
reads the shared [STEP fixture](../../tests/Reference/Step/step_splines.stp)
and the pinned closed-spline cylinder. The Record tests compare authored
splines and trims, including one parametric curve used on two surfaces
with different parameter units. The Convert tests compare decoded
geometry and move the rim seam to sample across it.

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture step-splines --output .reference/step_splines.solidcore.json
TEDTOOLKIT_STEP_SPLINES_SOLIDCORE_REFERENCE="$PWD/.reference/step_splines.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/(StepSplineRecordReaderTests|StepSplineReaderTests)/*'
```
