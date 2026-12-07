# Composite curve offsets

## Closed planar profiles

`BrepPrimitives.CreateOffsetProfile` accepts the closed contours of a
planar profile in arbitrary order. It orients the outside boundaries and
holes relative to the plane, trims the offset pieces, and assembles the
retained contours into planar faces. The Ops overload accepts portable
curve records.

```csharp
var rim = BrepPrimitives.CreateOffsetProfile(outline, 0.25, CurveOffsetSide.Right,
    roundCorners: true, shellRegion: true);
```

Left insets the material and right expands it. A negative distance swaps
the generated sides. A positive one-sided offset can keep the area
between the input and its offset. With both sides, the resulting sheet
is bounded by the retained offset contours.

An inset can remove an island or split a region across a narrow
connection. If every requested contour collapses and the result has
no closed planar region, the factory reports an arithmetic failure.
With both sides requested, surviving outside contours still bound a
sheet after the inside contours collapse.

## Curve pieces

`CompositeCurve3d.CreateUntrimmedOffsets` produces exact geometric pieces
from a collection of oriented composites. Each request selects left,
right, or both sides relative to the supplied normal. A negative distance
swaps a single-side request. When requesting both sides, the right offset
of each segment precedes the left offset.

```csharp
var pieces = CompositeCurve3d.CreateUntrimmedOffsets(
    [new(composite, CurveOffsetSide.Both)], new Vector3d(0, 0, 1),
    distance: 0.25, corner: CurveOffsetCorner.Chamfer);
var fitted = pieces[0].ApproximateAsSpline(1e-5);
```

Each segment offset preserves its input domain and traversal. The output
provenance records the input composite index, actual offset side, source
segment index and interval, and traversal direction. A corner piece
records both original endpoint parameters and identifies its geometric
role. Fitting a piece to a spline retains the provenance and returns the
maximum sampled deviation. Corner splines are retained by default.

For each request, segment offsets come first, then corners in joint
order. A declared closed composite or a composite with near-coincident
ends includes the closing joint. The projected tangent turn selects the
outside side. The turn magnitude must lie strictly between `1e-6` and
π minus `1e-6` radians, and the offset gap must reach the distance
tolerance. The segment pieces keep their full domains, including
degenerate offsets and the overlapping portions of inside turns.

| Corner mode | Construction |
| --- | --- |
| Linear extension | Extend the two endpoint tangents to their closest points. In a spatially skew corner the two extensions can end at different points. |
| Fillet | Construct a quadratic rational arc about the preceding source endpoint. For a continuous planar source joint the arc connects both offset endpoints at the offset radius. |
| Chamfer | Clip the extensions at the plane perpendicular to the corner diagonal and one offset distance from the source vertex. Connect the cuts and return the pieces in traversal order. The available linear extensions serve as the fallback if clipping cannot produce a chamfer. |

Corner pieces shorter than the distance tolerance are omitted. If the
corner construction yields no usable pieces, a polyline through the
midpoint of the tangent-line closest points fills the gap when possible.
Otherwise the fallback is a straight segment between the offset endpoints.

```csharp
var split = CompositeCurve3d.SplitOffsetsAtIntersections(pieces, tolerance: 0.001);
```

The search uses Cartesian splines, including matched-parameter fits for
directional offsets. The fitted curves establish cut parameters. Each
output piece evaluates the original geometry on its clipped interval.
Reversed directional offsets keep the existing parameter-to-source map.
Segment provenance records the retained interval in the original segment.
Corner provenance keeps both generating endpoints.

## Trimming and reassembly

```csharp
var trimmed = CompositeCurve3d.CreateTrimmedOffsets(
    [new(composite, CurveOffsetSide.Left)], new Vector3d(0, 0, 1),
    distance: 0.25, tolerance: 0.001);
var curves = trimmed.Select(piece => piece.ApproximateAsSpline(0.0025).Curve).ToArray();
var profiles = CompositeCurve3d.BuildFromCurves(curves, 0.001, 0.002);
```

For line segments and continuous clamped splines, the managed classifier
widens the point-to-source distance by the source evaluation error. An
uncertain comparison retains the piece. The
[fixed Rust regression](../../tests/Reference/composite_curve_operations.solidcore.json)
checks a translated offset whose rounded gap is slightly below the cutoff,
and a second source that puts the same piece inside the exclusion zone.

## Single-spline offsets

```csharp
var pieces = curve.CreateOffsets(new Vector3d(0, 0, 1), 0.25, CurveOffsetSide.Both);
```

For closed splines, the seam can receive an outside fillet. A collapsed
side contributes no directional piece. The default trim removes
retrograde and forbidden pieces, and `trim: false` returns the raw
geometry. The result records the source interval and the actual offset
side for directional segments. Both cap kinds record the generating
source endpoint and `CurveOffsetSide.Both`. Use the reassembly steps
above to order the pieces as closed or open chains.

## Verification of raw offsets

| Case | Observed behavior |
| --- | --- |
| Output representation | Native returns fitted spline pieces. Managed returns directly evaluable geometry and offers fitting per piece with a deviation result. |
| Left corners | Eight native corner maps in the fixture set carry the right-side flag. Managed stores the side that generated the corner. |
| Chamfer orientation | Ten native pieces in the fixture set traverse against the offset chain. Managed places the incoming extension, chamfer, and outgoing extension in traversal order. The replay reverses the native sample order and tangent sign for those pieces. |
| Empty input | Native reports an error with zero pieces. Managed returns an empty result. |

The upstream `my_test_cci_self` entry exercises the complete intersection
and trimming workflow.

## Verification of intersection splits

| Case | Observed behavior |
| --- | --- |
| Full self-retrace | Native removes the entire piece because the self-overlap spans both symmetric traversals. Managed clips the earlier traversal and retains the identical later trace. |
| Reversed offset cut | Native uses the two trimmed bounds as the reflection center. Managed applies the original reflection on both pieces, preserving the position at the cut. The probe verifies both maps explicitly. |

## Verification of single-spline offsets

| Case | Observed behavior |
| --- | --- |
| Provenance | The pinned single-curve implementation supplies no offset map on the captured pieces. Managed records the selected side and source interval for each piece and the generating endpoint for each cap. |
| Zero distance with both sides selected | Native reports an error when constructing a zero-radius cap. Managed returns both coincident raw traces, or one trace with trimming enabled. |
| Stationary offset tangent | The native start cap of the stationary parabola points along the Z axis. The managed cap uses the source tangent limit and stays in the parabola's plane. The replay verifies the native plane and both semicircle shapes. |

The single-curve cases run in the differential probe. The upstream
`my_test_cci_self` retains its complete trimmed composite workflow mapping.
