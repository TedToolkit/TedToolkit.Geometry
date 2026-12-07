# Surface measures

```csharp
var (netLengthU, netLengthV, areaEstimate) = surface.GetControlNetMeasures();
var (sizeU, sizeV) = surface.ApproximateSize();
var (du, dv) = surface.EstimateDerivativeLengths(domain);
```

The control-polygon calculation keeps the exponents of the differences,
lengths, running sums, and area product separate until the results are
converted to double. This preserves finite means even when the polygon
sum itself exceeds the finite double range. A result that exceeds this
range raises an arithmetic exception.
