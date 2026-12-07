# Swung surfaces and translational sweeps

The profile supplies the U basis and the trajectory supplies the V basis.
Both factories retain their degrees, expanded knots, and parameter domains.
They construct the tensor-product control net directly. A rational net uses
the product of the profile and trajectory weights for each control pair,
with unit weights for a polynomial input.

```csharp
var swung = BSplineSurface.CreateSwung(radialProfile, planarTrajectory, scale: 1.5);
var translated = BSplineSurface.CreateTranslationalSweep(spatialProfile, spatialTrajectory);
```

## Swung B-reps

`BrepPrimitives.CreateSwungSheets` accepts two ordered sets of bounded
curves and creates natural faces for each trajectory and profile pair.
Use `BrepOperations.CreateSwungSheets` with portable curve records.

The first profile's start sets a constant-Y plane. The first trajectory
is searched for plane contacts within the common parameter interval.
All pairs use the same horizontal normalization, the reciprocal of the
absolute X at the first contact. When the search has no contact, the
profile start supplies X. Each pair retains its own chart domains and
topology. Continuity and pole partitions form separate faces with
independent edges. Each natural face can reuse opposite edges as
periodic seams. A doubly closed patch can enclose a material region.
