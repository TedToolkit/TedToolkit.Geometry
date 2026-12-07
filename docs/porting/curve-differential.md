# Curve differential geometry and continuity

| SMLib symbol | Managed API |
| --- | --- |
| `smgu_SignedCurvature` | `CurveDerivatives3d.TryGetSignedCurvature` |
| `smgu_FrenetFromDerivatives` | `CurveDerivatives3d.TryGetFrenetFrame` |
| `smgu_EvaluateCurveContinuity` | `CurveContinuity.TryCompare` |

## Curvature and Frenet frame

`CurveDerivatives3d` contains the evaluated point and its first and second
derivatives in the curve parameter. The third derivative is optional.
The Frenet result stores the unit tangent and speed separately. It gives the
curvature vector, the principal normal and binormal when defined, and signed
torsion when the third derivative and binormal are available. The speed times
the tangent and the torsion times the binormal recover the corresponding
native vectors.

For a regular straight evaluation the curvature vector is zero and the
principal normal, binormal, and torsion are undefined. A stationary evaluation
has no Frenet frame or signed curvature. With a defined curvature vector, the
sign is negative when that vector points away from the supplied reference
direction. A zero dot product uses the positive sign, matching SMLib.

The managed solver normalizes the derivative directions and combines the
exponents of the speed and derivative magnitudes separately. This preserves
tiny but regular derivatives and avoids forming squared speed and the raw
triple product. The native curvature function suppresses nonzero results
below fixed derivative and cross-product magnitudes. Its Frenet function
can return an error for a regular straight or slowly parameterized evaluation
when torsion is requested. The fixtures check the native partial vectors and
the managed defined and undefined quantities.

## Continuity of two evaluations

The result reports parametric and geometric orders separately. Parametric
continuity compares derivatives in their supplied parameters. Geometric
continuity allows an orientation-preserving local change of parameter.
Coincident positions qualify at order zero. A stationary evaluation can
match at order zero. Both derivatives must be regular and forward-oriented
within the angular tolerance for G1. The default angle is half a degree,
expressed in radians by the API.

G2 compares the magnitudes of the curvature vectors with an absolute
tolerance of `1e-7` and compares the principal normal directions with the
angular tolerance when both are defined. The pinned routine compares the
lengths of the raw second derivatives and compares the first normal with
itself. This produces both false failures under reparameterization and
false matches across a change in principal normal.

With third derivatives on both sides, the G3 test compares the Taylor
coefficients after reparameterization. It estimates the first two parameter
change derivatives by projection onto the second tangent. The third-order
residual is measured perpendicular to that tangent because the third
parameter derivative can absorb its tangential part. The tolerance uses
the coordinate-scaled derivative thresholds and the first- and second-order
residuals, following the pinned algorithm.

Positional comparison uses `1e-12 * (1 + maximum position component
magnitude)`. Each parametric order uses `1e-6 * (1 + maximum component
magnitude of the derivative pair)`, and requires the corresponding geometric
order. A constant change of parameter speed can therefore produce C0 and G3
at the same join.
