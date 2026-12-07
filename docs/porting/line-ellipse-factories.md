# Checked line, segment, and ellipse factories

| C# entry point | SMLib v1.0.2 source | Contract |
| --- | --- | --- |
| `Line3d.TryCreate(origin, direction, out line)` | `SmApiCreateLine`, `SmLine::CreateCanonical` | Preserves the direction as displacement per unit of parameter. Each direction component lies in `[-1e18, 1e18]`, and the direction length is at least `1e-12`. The origin is finite. |
| `LineSegment3d.TryCreate(start, end, out segment)` | `SmApiCreateLineSegment`, `SmLine::CreateLineSegment` | Requires finite endpoints at a finite distance of at least `1e-12`. The domain is `[0, 1]`. `ToBSplineCurve()` produces the corresponding clamped degree-one control net. |
| `Ellipse3d.TryCreate(center, xRadius, yRadius, out ellipse)` | `SmApiCreateEllipse`, `SmApiConicInputsValid` | Creates an ellipse parallel to the world XY plane. Both radii exceed `1e-12`. Center coordinates and all four derived extents stay within `[-1e18, 1e18]`. The center excludes the native undefined-coordinate value. Each extent must differ from its center coordinate after rounding. |
| `Ellipse3d.EvaluateJet(angleRadians)` | `SmEllipse::EvaluateSTEP` | Computes position and the first three derivatives with respect to angle measured from the X semiaxis toward Y. The `ICurve3d` domain is `[0, 2π]`. |
| `Ellipse3d.ToBSplineCurve(degree)` | `SmEllipse::MakeNurb`, `N_CreateEllipticalArc` for a full turn | Uses a rational quadratic, quartic, or quintic control net on `[0, 1]`. The default degree is two. |

The checked factories return `false` and a default output on rejection.
The placed ellipse constructor accepts a `Frame3d` with positive finite
semiaxes. Spline conversion scales the circular control points along the
two local axes before applying the frame. Spline parameters refer to the
rational basis. Analytic parameters are angles in radians.
