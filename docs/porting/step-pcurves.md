# STEP associated parameter curves

`StepGeometryRecordReader.ReadParameterCurve` extracts a `PCURVE`'s
surface reference, the single curve in its `DEFINITIONAL_REPRESENTATION`,
and the chart unit factors. `ReadSurfaceCurve` retains the authored spatial
curve reference, the ordered direct surface and parameter-curve associations,
and the preferred representation.

`StepGeometryReader.ReadParameterCurve` follows those references to construct
a `StepParameterCurve`. It implements `ICurve2d` and can lift a sample onto
its associated surface. Conversion uses the selected representation context's
units and checks nested geometry and coordinate dimensions.

| Surface chart | U | V |
| --- | --- | --- |
| Plane | Millimeters | Millimeters |
| Cylinder or cone | Radians | Millimeters |
| Sphere or toroidal surface | Radians | Radians |
| Polynomial or rational B-spline | Original parameters | Original parameters |
| Revolution | Radians | Profile units |
| Linear extrusion | Profile units | Original translation parameter |
| Offset surface | Basis U units | Basis V units |
| Rectangular trim | Basis U units | Basis V units |

Each axis scales both the coordinates and direction of a UV line.
Curve parameters for a line, polyline or spline retain their original
speed. Conics use a chart whose axes have equal unit scales. An
associated surface instance is shared by its uses within one reader.
A planar curve can be reused, with its evaluator keyed by the curve ID
and both chart scales.

`StepGeometryReader.ReadCurve` returns a `StepSurfaceCurve` for
`SURFACE_CURVE`, `SEAM_CURVE`, `INTERSECTION_CURVE`, and
`BOUNDED_SURFACE_CURVE`. Its evaluator follows the authored spatial
curve. The preferred representation and the original order of direct
surface and UV associations remain available to downstream assembly.

`StepParameterCurve.ToSplineRecord` writes a bounded line, polyline,
parabola or spline as a portable UV trim with its original parameters.
It applies directed trims and preserves positive rational weights.
Circle, ellipse and hyperbola evaluators retain their analytic
parameterization. Their intervals require a basis change or fitting
before they can be used as portable UV splines.

| Pinned SolidCore regression | Managed evidence |
| --- | --- |
| `surface_curve_with_pcurves_shares_its_surface` | One shared cylinder, two seam curves separated by a turn, equal 3D lifts, preserved preferred representation, and an exact exported seam trim. |
| `pcurves_scale_with_the_surface_parameters` | Inches and degrees, an oblique shared UV line read on four chart types, and a rectangular trim inheriting its basis units. |
| Associated-item validation and `a_curve_that_refers_to_itself_is_an_error_never_a_crash` | Invalid representation contents, association cardinality, mixed-unit conics, invalid point dimension, and one- and two-instance trim cycles. |
| `curve_2d` and the spline and trim branches in `read.rs` | Polynomial polyline, signed parabola, circle, rational spline, and a reversed rational trim in normalized UV units. |

The [shared STEP fixture](../../tests/Reference/Step/step_pcurves.stp)
is read by [pinned SolidCore](../../tests/Reference/step_pcurves.solidcore.json)
and the [Record tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepAssociatedRecordReaderTests.cs),
which compare association order, shared definitions, planar line data,
and malformed references. The [Convert tests](../../tests/TedToolkit.Geometry.Tests/StepTests/StepParameterCurveTests.cs)
also check evaluator outputs and use four imported parameter curves as
authored B-rep trims. They verify strict topology, JSON record round trip,
area and indexed meshing.

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture step-pcurves --output .reference/step_pcurves.solidcore.json
TEDTOOLKIT_STEP_PCURVES_SOLIDCORE_REFERENCE="$PWD/.reference/step_pcurves.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/(StepAssociatedRecordReaderTests|StepParameterCurveTests)/*'
```
