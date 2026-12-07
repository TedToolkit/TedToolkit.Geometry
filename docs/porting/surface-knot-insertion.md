# Surface knot insertion

```csharp
BSplineSurface refined = surface
    .InsertKnotsU([u1, u2, u2])
    .InsertKnotsV(4, new ParameterInterval(v0, v1));
BSplineSurface byDistance = refined.InsertKnotsUByDistance(targetDistance);
```
