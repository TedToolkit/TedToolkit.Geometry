# B-rep ray and point intersections

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
var witnesses = box.RayIntersection(new(-5, -5, 4), new(1, 1, 0));
foreach (var hit in witnesses)
    Console.WriteLine($"{hit.Face} at {hit.Point}, normal {hit.OutwardNormal}");
```

`Brep.RayIntersection` returns the face ID, its UV coordinates, the
evaluated point, and the unit normal on the exterior side. At the first
ray station a shared edge or vertex can have several face witnesses.
When the solver finds only a topological edge or vertex, an incident
trim supplies a face and its UV witness. The managed fallback uses face
IDs in snapshot order. The pinned implementation uses its native
incidence traversal order.

A ray starts searching at `point + stepOff * direction`. The input
direction's magnitude is preserved in both reported parameters.

| Parameter | Meaning |
| --- | --- |
| `RayParameter` | Parameter on the ray from the original origin |
| `ReportedParameter` | Parameter measured from the stepped origin, minus twice the supplied body tolerance, matching the pinned entry point |

For a zero step, a contact at the origin has `RayParameter` zero and
`ReportedParameter` equal to minus twice the body tolerance. A point
query omits the direction and leaves both parameters null. It keeps
qualifying face contacts near the point. At an exact collapsed trim the
ray resolves to one face witness, while the point query retains both UV
endpoints when they differ.

The zone tolerance and the supplied body tolerance default to `1e-5`
model units. Both contribute to support contact tolerance. The zone
tolerance governs trim membership and edge and vertex contact.
Ray candidates are grouped within the larger of the zone tolerance and
twice the body tolerance in ray parameter space. Managed snapshots
currently carry no per-entity tolerances, and the native solver also uses
the participating entities' stored tolerances. The same-station ordering
among different faces is by face ID.
