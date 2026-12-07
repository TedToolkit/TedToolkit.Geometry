# coordinate frame

| Native geometry operation | Managed API |
| --- | --- |
| Default constructor, `Init` | Default value and `Identity` |
| Vector and scalar constructors, `SetCanonical` | `TryCreate` using a point and two vector values |
| `SetSTEPCanonical` and the plane constructor | `TryCreateFromStep` and `FromPlane` |
| Source and target placement constructor | `CreateAlignment` |
| `GetCanonical` and axis or origin accessors | `Origin`, `XAxis`, `YAxis`, and derived `ZAxis` |
| `TransformPoint` and `TransformVector` | `ToWorld` point and vector overloads |
| `InvTransformPoint` and `InvTransformVector` | `ToLocal` point and vector overloads |
| `MirrorPoint` and `MirrorVector` | `Reflect` point and vector overloads |
| `Translate`, `RotateAboutAxis`, `RotateAboutAxisAtPoint` | `Translate` and the two `Rotate` overloads |
| `TransformAxis2Placement`, `Invert` | `Then`, `Inverse` |
| `ComposeFromAngles`, `DecomposeToAngles` | `FromEulerAngles`, `ToEulerAngles` |
| `GetMatrix`, `GetMirrorMatrix`, `Load4x4`, `SetFrom4x4` | `CopyColumnVectorMatrixTo`, `CopyReflectionMatrixTo`, `CopyRowVectorMatrixTo`, `FromRowVectorMatrix` |
| `operator==`, `IsIdentity`, `AreCoaxial`, validity checks in `AssertValid` | `IsApproximatelyEqualTo`, `IsIdentity`, `IsCoaxialWith`, `IsValid` |

Parallel reference directions use the upstream fallback axis selection. Rotations
take radians. When a rotation direction has zero length, SMLib uses the world X
axis. `Then(other)` applies this frame first and `other` second. The two matrix
layouts are both serialized row-major. The column-vector layout stores the translation
in the last column, and the row-vector layout stores it in the last row. Importing a
row-vector matrix assumes orthonormal input and reconstructs Z from X and Y.

The managed factories return failure without exposing partial mutation. Invalid
nonfinite construction data and degenerate plane normals are rejected at the API
boundary. Native copy and reference access correspond to value copy. Native
`Draw`, `Dump`, RTTI, and assert-reporting transport are presentation or
diagnostic copies outside the geometry API.
