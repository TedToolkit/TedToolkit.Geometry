# Geodesic curve offsets

`SurfaceGeodesicOffset.Create` accepts a parameterized surface, a UV rectangle,
and an interval of a spatial guide. At each station it projects the guide to
the surface and follows a unit-speed geodesic perpendicular to the projected
tangent. Left is the natural surface normal crossed with the forward tangent.
The cubic interpolates the geodesic endpoints at the original guide parameters.

For example, a line pointing along positive X in the XY plane offsets toward
positive Y on its left.

```csharp
var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
var guide = new LineSegment3d(new(2, 5, 0), new(18, 5, 0));
var offset = SurfaceGeodesicOffset.Create(plane, new(0, 0, 20, 10), guide,
    new(0, 1), 3, CurveOffsetSide.Left, 1e-6);
var midpoint = offset.Curve.Evaluate(.5);
```

The integrator doubles its Runge–Kutta steps from 16 up to 4096 per shot.
The fit refines from 17 to at most 1025 stations and measures the model-space
deviation at the midpoints between stations. The kernel returns that measured
deviation even if the station limit is reached first. On a periodic surface,
shots may cross a full-period seam. A shot leaving an open side of the UV
rectangle causes a `GeodesicOffsetException`.

`CurveOperations.OffsetOnSurface` takes a portable curve and a one-face
`BrepRecord`. It uses the face's UV rectangle as the integration boundary,
independent of its trimming loops, and refuses a fit whose measured deviation
exceeds the requested tolerance. It returns a portable cubic spline and the
measured error.
