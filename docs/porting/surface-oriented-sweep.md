# Oriented sweeps

`BSplineSurface.CreateSweep` carries one section along a regular spline
trajectory. The section is expressed in local XYZ coordinates. Local X
follows the trajectory tangent. An optional scale spline supplies three
coordinate gains over the trajectory's active domain.

```csharp
var surface = BSplineSurface.CreateSweep(section, trajectory, tolerance: 0.001,
    scaleCurve: scale, options: new(InitialNormal: new Vector3d(0, 0, 1)));
```

The builder groups straight and curved portions and bisects Bézier
spans for section placement. By default, it fits through the placed
sections at averaged chord-length sites. Each straight or curved group
contributes one unit of sweep parameter. The transverse domain comes
from the original section, and `SurfaceSweepOptions.Axis` selects the
output sweep axis.

## Exact trajectory isocurve

Set `TrajectorySectionParameter` to a section endpoint or an interior
parameter where the unscaled section passes through local `(0, 0, 0)`.
The specified isocurve retains the original trajectory domain, position,
and one-sided derivatives. The sweep degree must be at least the
trajectory degree. The default degree is raised when needed.

```csharp
var guided = BSplineSurface.CreateSweep(section, trajectory, tolerance: 0.004,
    scaleCurve: scale, options: new() { TrajectorySectionParameter = 0.5 });
BSplineCurve rail = guided.CreateIsoCurveAtV(0.5); // Default sweep axis is U.
```

[Guided lofts](surface-guided-loft.md) interpolate ordered sections
between independent boundary rails. Sweeps with multiple profiles have
a separate entry in the [porting plan](README.md).

## Verification

Six additional sweeps check exact guidance at the start, end, and
interior of the section, including rational trajectories, degree
elevation, and joins of straight and curved pieces. The 784 one-sided
rail observations check the original path, the extracted isocurve, and
the two sides of the surface. Maximum managed rail differences from
the input equal `9.16e-16` in position and `2.55e-14` in first
derivative. The relative denominator differs by at most `4.45e-16`.

An independent planar sweep formula checks 1,782 positions across
the guided surfaces. The largest managed deviation is `1.63e-6` model
units. Two native rational cases exceed their input tolerance of
`0.004` away from the rail. Their maximum deviations are
`0.00720` after degree elevation and `0.0579` on the multi-piece
trajectory. Both native rails still agree with their input paths.

The original `CreateSweepSurface` regression selects the
translational route. Its TUnit counterpart covers that route.
The oriented cases run through the separate native replay.
[Translational sweep regression](surface-tensor-sweeps.md)
