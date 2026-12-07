# Multi-profile sweeps

`BSplineSurface.CreateProfileSweep` builds a polynomial surface on the
unit square from at least two profiles and two rails. U runs along the
rails and V runs across the profiles. Supply both families in their
crossing order. Each pair must meet within the intersection search
tolerance. One family can close across the seam.

```csharp
var surface = BSplineSurface.CreateProfileSweep(profiles, rails,
    new(IntermediateRailControls: 4, Blend: SweepProfileBlend.Quintic));
```

The construction interpolates the prepared profile rows. Between
profiles, the swept isocurves along the rails can deviate from the input
rails. The polynomial conversion tolerance applies to preparing each
rational curve. For exact boundary rails and optional C1 or G1
conditions, use the [guided loft](surface-guided-loft.md).
