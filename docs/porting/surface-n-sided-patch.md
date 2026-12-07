# N-sided patch fans

`BSplineSurface.CreateNSidedPatch` fills a closed loop of three or
more polynomial B-spline curves. Supply the curves in traversal order,
with each end touching the next start. The comparison allows a
configurable model-space gap, which defaults to `1e-7`.

```csharp
var (patches, center) = BSplineSurface.CreateNSidedPatch(
    boundaries, angularToleranceRadians: 12 * Math.PI / 180,
    crossBoundaryFields: fields);
```

Pass an empty span or one field slot per side. A null slot derives
the endpoint vectors from the neighboring boundary tangents. A
supplied field is a polynomial spline of Cartesian vectors. The
algorithm orients its two halves against those neighboring tangents.
The angular tolerance is used to fit the derivative fields, with half
that tolerance used for fields on the internal radial edges.

## Certified boundary sheets

`BSplineSurface.CreateCertifiedNSidedPatch` takes three to 64
ordered polynomial splines. Constant positive weights are accepted.
The result supplies the patch fan, its center and separate positional
bounds for the prescribed boundary and radial seams. The SolidCore
radial derivative limiter shortens selected field controls while
preserving the corner twists. Its positional certificate covers G0
continuity.

```csharp
var (sheet, certificate) = BrepOperations.CreateNSidedSheet(curveRecords);
var mesh = BrepTessellator.TessellateAll(sheet);
```

Supply the records in loop order. The sheet builder determines each
curve's direction from its endpoints and shares one spatial edge per
radial seam. A failed closure reports the join index and measured gap
through `BrepBoundaryGapException`. `NSidedPatchToleranceException`
reports the computed bounds when either exceeds the requested tolerance.

`BrepOperations.CreateBoundarySheet` creates one Coons face for a loop
of three or four curves and a certified fan for a larger loop. A
triangular Coons chart keeps its collapsed side as a singular trim.
[Pinned SolidCore comparisons](solidcore.md) cover patch charts, sampled
geometry, topology, certifiable bounds, and welded mesh indices.

## Verification

The cases include three-, four-, and five-sided loops, nonplanar
geometry, nonunit and different parameter domains, mixed degrees
and multiple spans, full and partial transverse fields, flipped
field orientations, and supplied center data. Both implementations
reject a gapped loop and a rational boundary. Independent checks
compare 2,574 points with the original boundary curves and
1,287 shared-seam samples. The maximum seam position and
along-seam tangent gaps are `6.67e-16` and `8.75e-15`.
The largest sampled angle between adjacent normals is `0.577°`.
No upstream executable regression directly calls either patch
constructor.
