# B-rep copying

```csharp
using TedToolkit.Geometry;

var source = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 5, 6);
var copy = source.Copy();
```

`Copy` creates a new B-rep snapshot with its own topology. Topology IDs keep
their indices. The copied tables retain the same incidence, directed uses,
singular trims, region flags, and typed attributes. The two snapshots share
the immutable support geometry. Copying preserves curve types and the exact
parameterization of all curves and surfaces.
