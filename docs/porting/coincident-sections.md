# Coincident section trimming

```csharp
BSplineCurve retained = curve.RemoveCoincidentSections(tolerance: 0.001);
```

The method reads the range results of spline self-intersection. A crossing
or a closed seam reported as an isolated point leaves the domain intact.
Contiguous outward and return traces are treated as one retrace interval,
including retraces with straight and curved spans.

- A range that begins at the original start trims through the end of the range.
- A range that ends at the original end trims back to the start of the range.
- A range that touches neither original endpoint becomes the retained interval.

## Verification

For a full-multiplicity knot joining two identical straight traces with a
position jump, native self-intersection yields only points and retains
`[0, 2]`. Managed self-intersection identifies the coincident spans and
retains `[1, 2]`. The replay compares both exact traces at five parameters.
It also verifies 24 generated rational foldbacks in both orientations,
explicit tolerance thresholds, and invalid inputs. The native corpus has
no standalone regression for this operation.
