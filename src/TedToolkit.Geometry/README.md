# TedToolkit.Geometry

A managed double-precision geometry and B-rep kernel for CAD applications. Construct exact geometry, evaluate curves and surfaces, and inspect or operate on runtime topology using .NET.

Targets .NET 10. The package family is in alpha preview and supported input domains are documented in the capability guide.

## Install

```sh
dotnet add package TedToolkit.Geometry --prerelease
```

## Quick start

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
Console.WriteLine(box.GetVolume().ToString("F0")); // 6000
```

Coordinates and tolerances use model units. The box volume is 6,000 cubic model units.

## Capabilities

| What you can do | How to start |
| --- | --- |
| Create and transform geometry | Frames, vectors, analytic primitives, B-spline and NURBS curves, surfaces and volume maps. [Geometry foundations](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#geometry-and-numerical-foundations) |
| Evaluate, fit, approximate and edit curves | Derivatives, bounds, arc length, parameterization, knot operations and curve fitting. [Curve capabilities](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#curves-and-curve-editing) |
| Place links along a path | Use `ChordSpacing.TryCreateCopies` to keep a fixed straight-line distance between pins. Call `ChordCopy.GetPlacement` with the original pin and the pattern normal to map a link into place. |
| Evaluate and edit surfaces | Tensor-product and analytic surfaces, trimming, extension and fitting. Use `SurfaceProjector.TryProject` on a `ToroidalSurface3d` to find the nearest point on either side of a spindle torus. [Surface capabilities](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#surfaces-and-surface-editing) |
| Construct and validate B-reps | `BrepPrimitives`, `Brep` and supported sweep, loft, Boolean, offset and blend operations. [Solids and topology](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#solids-and-topology) |
| Measure and query geometry | Volume, area, mass properties, curve length and midpoint, distance and plane witnesses (`PlaneDistanceQueries`), intersections, point classification, physical cylinder and face boundary extents, principal-curvature radius, planar-edge tolerance, rays and conservative ray bounds. Use `Brep.RayFireAtShell` to restrict a ray query to one shell and inspect `HitAtStart` when a hit falls within the start tolerance. [Query capabilities](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#solid-queries-and-measurements) |
| Work with plane domains and placements | Clip curve ranges to a plane domain, match an oriented face and construct a proper placement frame from its z direction. |
| Prepare exact drawing geometry | Clip view polylines, identify straight profile runs and corners, read circles and align or project dimension strokes in a 2D view. |

## Related packages

This package has no dependencies on the sibling Geometry packages. Use [TedToolkit.Geometry.Record](https://www.nuget.org/packages/TedToolkit.Geometry.Record) for portable data, [TedToolkit.Geometry.Convert](https://www.nuget.org/packages/TedToolkit.Geometry.Convert) for exchange, [TedToolkit.Geometry.Ops](https://www.nuget.org/packages/TedToolkit.Geometry.Ops) for record-based modeling, and [TedToolkit.Geometry.Tess](https://www.nuget.org/packages/TedToolkit.Geometry.Tess) for meshes.

## Further documentation

- [Capability index and verified input limits](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md)
- [Geometry and topology model](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/geometry-model.md)
- [Repository overview](https://github.com/TedToolkit/TedToolkit.Geometry)

## License

[LGPL-3.0-only](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/LICENSE). Included license texts and notices identify the applicable third-party terms.
