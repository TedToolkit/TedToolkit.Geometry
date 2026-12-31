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
| Grow a strip from a spline edge | Use `BSplineSurface.CreateExtensionStrip` for a separate surface. The signed angle controls the direction of the straight rulings. [Strip parameters](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#measure-a-sheet-extension) |
| Place links along a path | Use `ChordSpacing.TryCreateCopies` to keep a fixed straight-line distance between pins. Call `ChordCopy.GetPlacement` with the original pin and the pattern normal to map a link into place. |
| Edit a local spline grid | Split cells with `TSplineSurface3d.SplitCells` and move visible controls. Build the resulting sheet with `BrepPrimitives.CreateTSplineSheet`. [T-spline editing](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#split-one-cell-of-a-t-spline) |
| Place and edit a T-spline | `TSplineSurface3d.CreateFlatOnPlane` returns the local cage and its placement. Use `GetPlacedControlNet` to inspect visible controls and `BrepPrimitives.CreatePlacedTSplineSheet` to build the sheet with its frame. |
| Edit a Form surface | `FormControlCage3d.TryFitSurfacePoints` fits selected limit positions. After changing the cage, call `FormTargetPull.CheckClearance` to verify the affected faces against the target. |
| Repeat a Form around an axis | `FormCircularSymmetry3d.Project` returns a cage and its sector correspondence. Use `TryConstrain` to apply later edits to every copy. |
| Keep a repeated Form aligned | For a displayed shaft, call `FormCircularSymmetry3d.ProjectPlaced` with the local cage, its placement and the displayed line. Keep the returned symmetry for `TryExtrudeFaces`. Pass the resulting history and symmetry to `TryRefineCircularFaces` on the extruded cage. |
| Copy sharpness between sectors | Use `TryRepeatSharpness` on the projection result before subdividing. Supply the original edges and corner values. Keeping a sector with a smooth rim can clear a sharp copy. |
| Move a circular Form | Call `TryFitControlEdits` on the bound symmetry. Use a null preview level for controls or the displayed subdivision level for surface points. Read the new cage and placement together. |
| Smooth around a cut | Use `TrySmoothWithTrimWall` to update the edited levels and the wall preview together. The two rim IDs follow their foot. Picking just the rim produces no smoothing edit. |
| Edit a refined Form | Call `TryBuildLevelLayout` on the original cage. Choose visible controls with a nonnegative entry in `ControlLevels`. Save the replacement levels from `TryFitRefinedPoints` with the face split sequence. |
| Pull controls toward a body | Use `FormTargetPull.TryApplyPull` for a base cage. Inspect the fit's `Affected` and `Rest` results to check the edited and untouched regions. `TryPullProfile` fixes the outer guide row and column on each side. A refined or profile pull reports `NotMeasured` for surface clearance. |
| Refit a spline patch | Use `BSplineSurface.RefitUniform` to preserve its parameter rectangle. Use `RebuildUniform` for a unit-square fit with a certified deviation bound. |
| Keep a seam closed during refit | Supply the matching sides and their direction to `BSplineSurface.RefitSharedPatches`. Inspect the final deviation bounds in patch order. [Shared edge example](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#refit-a-group-of-patches) |
| Refit a face while keeping its seam order | Use `Brep.RefitSplineFacesWithReport`. A deviation miss returns the proposed bounds. A continuity loss identifies the first edge whose measured order declined and gives both normal angles in degrees. |
| Inspect a face before editing | Call `Brep.ReadFaceControlNet` with a point budget. Use `convertToFreeform: true` for the exact editable form of a supported analytic face. [Control nets](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#inspect-the-support-of-a-face) |
| Replay a face edit | Save a field with `Brep.CreateFaceOffsetField` and replay it on the edited support with `WithFaceOffsetField`. [Surface editing](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#replay-a-face-edit) |
| Evaluate and edit surfaces | Tensor-product and analytic surfaces, trimming, extension and fitting. Use `SurfaceProjector.TryProject` on a `ToroidalSurface3d` to find the nearest point on either side of a spindle torus. [Surface capabilities](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#surfaces-and-surface-editing) |
| Extend a curved sheet | Use `Brep.ExtendSheetFeature` for straight tangent rulings. Check `MiddleOnly` to see whether the distance was met only at the midpoint. [Sheet extension](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#measure-a-sheet-extension) |
| Construct and validate B-reps | `BrepPrimitives`, `Brep` and supported sweep, loft, Boolean, offset and blend operations. [Solids and topology](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#solids-and-topology) |
| Measure and query geometry | Volume, area, mass properties, curve length and midpoint, distance and plane witnesses (`PlaneDistanceQueries`), intersections, point classification, physical cylinder and face boundary extents, principal-curvature radius, planar-edge tolerance, rays and conservative ray bounds. Use `Brep.RayFireAtShell` to restrict a ray query to one shell and inspect `HitAtStart` when a hit falls within the start tolerance. [Query capabilities](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#solid-queries-and-measurements) |
| Work with plane domains and placements | Clip curve ranges to a plane domain, match an oriented face and construct a proper placement frame from its z direction. |
| Lay out a joint plate | Use `JointPlateLayout.CreateJoint` and `CreateLayout` for measured plates and drilled packers on both sides. Use `CreateOutline` for the boundary. Call `PlaceHoles` to locate the hole centres, then `CreatePlateRegion` to check clearance and form the cut profile. [Member measurements and hole fitting](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#lay-out-a-joint-plate) |
| Lay out a living hinge | Call `Brep.ReadLivingHingePlate` to project the material onto the sketch plane. Pass the field and plate loops to `LivingHingePattern.Plan` in millimeters. Use `LivingHingeSlot.ToRegion` for the cut outline and `LivingHingePattern.TurnFrame` for placement. |
| Fit a helix on a round face | Call `Brep.PlaceHelix` for a selected face. After an edit, pass the ordered bodies, saved body name and previous pick to `Brep.ReplayHelix`. Retain the returned body name and projected pick for the next edit, then call `HelixPlacement.Fit` on the placement. Use `DatumCurveQueries.GetPointAtFraction` for an arc-length station. |
| Join projected straight runs | Pass pieces from one planar family to `DrawingLineConsolidation.MergeFamilyLines`. Branches, corners and arcs stop a run. |
| Place an imported spatial arc | Pass the center, radius, degree angles and extrusion vector to `SpatialArcPlacement.ReadArc`. Use `ReadBulge` for a polyline segment and `GetExtentPoints` for the world-coordinate extrema. |
| Keep a leader on a sampled edge | Save `Polyline3d.GetNearestLengthFraction` at the pick. Read the same station with `GetPointAtLengthFraction` when the edge changes. |
| Prepare exact drawing geometry | Set `OrthographicSceneOptions.DrawLines` to show selected placements while all placements participate in occlusion. Clip polylines, carry hidden-line dash phase across joins and place dimensions. Use `DrawingBreakMap.KeepsDirection` before displaying an angle across a view break. Lay out rotated text, table lines and arrows with `AnnotationTextFrame` and `AnnotationLayout`. |

## Pick a point inside a trimmed face

Pass a face ID, a point near that face and a positive reach in model units
to `Brep.TryGetFacePointClearOfEdges`. The search projects onto the trimmed
surface and checks the distance to the boundaries of holes as well as the
outer rim. On a thin wall the available space can limit the clearance.
Check the return value before using the point.

## Measure how far a curve reaches

Use `DirectionalReach.TryGetDirection` to create a unit vector from two points.
`TryMeasure` returns the smallest and largest signed projections of a point
sequence and the first point with the largest projection. For a circular
arc, `TryMeasureArc` also checks extrema between the ends. Supply a span in
radians and a point halfway along the arc to distinguish its two possible
orientations.

## Plan slots in a plate

This example creates a 60 mm by 100 mm plate with its top at Z = 0. It places
a 40 mm wide hinge field across the middle of the plate. The default pattern
uses a 20 mm slot, a 3 mm bridge and 1.5 mm between rows.

```csharp
using TedToolkit.Geometry;

var sketch = Frame3d.Identity;
var body = BrepPrimitives.CreateBox(sketch.Translate(new(0, 0, -2)), 60, 100, 2);
var plate = body.ReadLivingHingePlate(sketch).Regions.Single();
var field = new PlanarProfileLoop([
    new ProfileLine(new(0, 30), new(60, 30)),
    new ProfileLine(new(60, 30), new(60, 70)),
    new ProfileLine(new(60, 70), new(0, 70)),
    new ProfileLine(new(0, 70), new(0, 30)),
]);
var spec = new LivingHingeSpec();
var plan = LivingHingePattern.Plan([field], [plate.Outer], spec);
Console.WriteLine($"{plan.Rows} rows, {plan.Slots.Length} slots");
```

For this plate the pattern contains 95 slots in 27 rows. For a plate with
through holes, pass the outer loop and every hole loop together. The slot
coordinates are in the hinge frame. Apply the same rotation with
`LivingHingePattern.TurnFrame` when placing the outlines.

To cut the plate in the example, keep the original sketch frame and pass the
same field to `LivingHingeCut.Create`. The returned tool reaches beyond
both caps. `CutThroughPrism` checks that the plate has a uniform section
along the sketch normal and that the tool spans its thickness.

```csharp
var cut = LivingHingeCut.Create([body], sketch, [field], spec);
var slotted = cut.CutThroughPrism(body);
Console.WriteLine(slotted.GetVolume(1e-8));
```

Use `BrepMassWork` with the `TryGetMassProperties` overload to set a shared
poll limit for the initial integration and the optional rotated pass. Read
`TurnedPasses` to see whether the part required a second integration.

## Related packages

This package has no dependencies on the sibling Geometry packages. Use [TedToolkit.Geometry.Record](https://www.nuget.org/packages/TedToolkit.Geometry.Record) for portable data, [TedToolkit.Geometry.Convert](https://www.nuget.org/packages/TedToolkit.Geometry.Convert) for exchange, [TedToolkit.Geometry.Ops](https://www.nuget.org/packages/TedToolkit.Geometry.Ops) for record-based modeling, and [TedToolkit.Geometry.Tess](https://www.nuget.org/packages/TedToolkit.Geometry.Tess) for meshes.

## Further documentation

- [Capability index and verified input limits](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md)
- [Geometry and topology model](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/geometry-model.md)
- [Repository overview](https://github.com/TedToolkit/TedToolkit.Geometry)

## License

[LGPL-3.0-only](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/LICENSE). Included license texts and notices identify the applicable third-party terms.
