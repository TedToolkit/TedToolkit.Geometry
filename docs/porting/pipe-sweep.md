# Pipe sweeps

`BrepPrimitives.CreatePipeSweep` builds a constant-radius circular boundary
along a B-spline centerline. The initial profile orientation follows the
native alignment and uses the first path tangent as its normal. The default
mode transports that orientation along the path. `translateProfile: true`
maintains the initial profile orientation at every station.

Rotating sections require continuous tangent directions. Fixed-orientation
sections can reach a sharp bend, where the two adjacent walls use the same
circular edge. Straight and translational paths use exact tensor-product
geometry. Revolving the circular section gives an exact wall on a circular
centerline. For other smooth paths, the shared spline sweep fitter samples
the moving frame and retains the centerline parameter for section evaluation.
The default fitting tolerance is one thousandth of the half diagonal of the
path's control bounds.

Open paths can be capped with two disks. With coincident ends and matching
tangents, the wall closes across one shared section and omits the disks.

```csharp
using TedToolkit.Geometry;

var path = BSplineCurve.CreateCubicFromControlPoints(
    [new(0, 0, 0), new(5, 5, 0), new(10, 0, 0), new(15, 5, 0)]);
var pipe = BrepPrimitives.CreatePipeSweep(path, radius: 1);
```

## Native mapping and verification

| Native entry points | Managed entry point | Pinned regression |
| --- | --- | --- |
| `SmApiCreatePipeSweep`, `SmPrimitiveCreation::CreatePipeSweep` | `BrepPrimitives.CreatePipeSweep` | `TestSmPipeSweep` |

The single TUnit test replays the original capped cubic and verifies its
trajectory samples and boundary. Supplemental cases cover the uncapped
original, straight and circular centerlines, rejected null paths and zero
radii, a spatial cubic, and both orientations on a degree-one bend. The
translation cases call the kernel entry point directly to exercise the flag.

The test compares oriented topology, support geometry, and mass properties
where the native body has equivalent incidence. It compares the original
curved rail by geometric projection within `0.008` model units. Direct
checks on exact straight and translated edges use `1e-10`. The closed
circular rail comparison allows `0.001` for the native fitted seam. Managed
sections on the two fitted examples independently satisfy radius and tangent
orthogonality within `2e-4` at sampled parameters. Solid properties match
within `1e-4` relative tolerance, including geometry-based checks of the
volume from the cross section and path.

Two pinned behaviors differ. Requesting caps on the native closed circle
adds two coincident disks at the seam and the recorded signed volume is
negative. The managed seam uses the same shared section for either cap
selection. On the tested nonplanar cubic, the native capped call returns
`SM_ERR` with a null result and the uncapped call returns four walls. The
managed fit retains one continuous circular wall and can cap its two ends.
The test checks the native open wall samples against the circular tube and
asserts the managed capped volume independently.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/CreatePipeSweepTests/*'
```

In PowerShell, set `TEDTOOLKIT_PIPE_SWEEP_REFERENCE` to the absolute snapshot
path before running TUnit.
