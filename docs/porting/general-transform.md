# general transform

## Geometry API mapping

| Native operation | Managed API |
| --- | --- |
| Default construction, `Init`, the scalar or vector constructors, `SetCanonical`, `CreateCanonical` | Default value and `Identity`, or the point-and-basis constructor with an optional Z axis |
| Construct from source and target bases | `CreateAlignment` |
| `GetCanonical`, `GetToOrigin`, `GetToDisp`, and the three basis accessors | `Origin`, `XAxis`, `YAxis`, `ZAxis` |
| `SetToOrigin`, `SetToDisp`, `SetToXAxis`, `SetToYAxis`, `SetToZAxis`, `InitExt` | `WithOrigin`, `WithXAxis`, `WithYAxis`, `WithZAxis`, `WithAffineExtension` |
| Raw constructor, `GetMatrix`, `SetMatrix` | `FromRowVectorMatrix`, `CopyRowVectorMatrixTo` |
| `LoadNLibTransform`, `SetNLibTransform`, `Transpose` | `CopyColumnVectorMatrixTo`, `FromColumnVectorMatrix`, `Transpose` |
| `TransformPoint`, `TransformVector`, `InvTransformPoint`, `InvTransformVector` | Point and vector overloads of `Transform` and `TryInverseTransform` |
| `ConcatTransform`, `InvertSimple` | `Then`, `TryInvert` |
| `MirrorSimple`, `ProjectToPlaneSimple` | `TryReflect`, `TryProjectOntoPlane` |
| `ScaleSimple`, `TranslateSimple`, both axis rotations, `TransformSimple` | `Scale`, `Translate`, both `Rotate` overloads, `TransformBy` |
| `IsUnitOrthonormal`, `LoadAxis2Placement`, `SetAxis2Placement` | `IsUnitOrthonormal`, `TryGetFrame`, `FromFrame` |
| `ComposeFromAngles`, `DecomposeToAngles` | `FromEulerAngles`, `TryGetEulerAngles` |
| `IsOrthogonal`, `IsAxisAligned`, matrix portion of `operator==` | `IsOrthogonal`, `TryGetAxisAlignment`, `IsApproximatelyEqualTo` |
| `EvaluateSimple`, `InvEvaluateGuessPointSimple`, coordinate part of `GlobalPointSolveSimple` and `LocalPointSolveSimple` | `Evaluate` and the point form of `TryInverseTransform` |
| `EvaluateBoundingBoxSimple` | `EvaluateBounds` with optional source basis and paired axis-aligned and oriented outputs |

`Then` applies the receiver and then the argument. Row and column matrix layouts
both store their rows contiguously. Matrix exchange, composition, and full inversion
use all sixteen values. Point and vector evaluation applies the same affine
three-coordinate rule as SMLib, with no division by a homogeneous coordinate.

The optional Z axis is the raw cross product of X and Y. Zero-length rotation axes
fall back to the world X direction. Singular and nearly singular inverses follow
the native determinant cutoff of `1e-12`. The source and target constructor
composes the unchanged source with the target when the source cannot be inverted.
Failed managed `TryInvert` and point/vector inverse methods instead report their
failure through the Boolean return and reset the output value.

`Scale` scales the basis components and preserves the translation by default.
With an input center, it subtracts the center mapped through the scaled basis from
the old translation. This follows the executable `ScaleSimple` behavior. Use
`Then` with a separate scale transform to scale an already mapped point in target
space. The volume derivative cube uses the native indexing order and actual
`GW_MAX_DERIV` limit of five.

## Bounding boxes

[`EvaluateBounds`](../../src/TedToolkit.Geometry/Transform3d.Bounds.cs) returns
both the [axis-aligned extent](bounds-3d.md) and its [pseudobox](pseudobox-3d.md).
It uses the supplied pseudobox's directions and the separate input extent's
intervals. The output type owns both results, with the same values for the
native call's aliasing and separate-output arrangements on finite oblique inputs.

An omitted basis selects XYZ. The native test adapter passes explicit XYZ to
capture the branch intended for the omitted argument.

The aligned branch retains the pinned rule. It scales each interval by the
reciprocal of the corresponding transformed axis length, translates by the dot
product of that axis with the transform origin, and applies the native signed
permutation. For example, X interval `[1, 5]`, X basis `(2, 0, 0)`, and origin
`(1, -2, 0.5)` produce X interval `[2.5, 4.5]`. If the transformed basis is
singular, the source basis remains in place. The aligned rule can produce NaN
and infinity for a collapsed axis.

A finite box with an oblique source basis follows the corner-sampling branch.
With an unbounded oblique input, both outputs are fully unbounded and the
managed pseudobox uses XYZ, matching a freshly initialized native output.

## Related source work

| Source portion | Owner |
| --- | --- |
| `GetNaturalParamDomain`, `GetDegree`, `GetKnots`, `GetNumberControlPoints`, exact B-spline mapping, isoparametric curve and surface mapping, continuity and boundary predicates, solution containers, composited or oriented volumes | Batch 04 parametric volumes using `Transform3d` for affine evaluation |
| Volume-level copying, equivalence, and validation | Batch 04 parametric volumes. Matrix value copying and equality are available now. |
| `ReadFromDB`, `WriteToDB` | Batch 11 model I/O |
| Drawing, native type and memory accounting, and debugger output | Native infrastructure or host presentation |
