# Exact round removal

`ExactRoundBuilder.TryRemoveRound` removes one fillet from a manifold
solid. Pass the fillet face ID and a model-space tolerance. The
method returns a new B-rep and the restored sharp-edge ID in that snapshot.
Its input can be retained across both successful and refused edits.

For a four-sided fillet, the algorithm follows SolidCore WR-606. It finds opposing contact rails
on tangent planes and intersects those planes with each end face to
recover the corner points. The straight edges incident to the old
corners are continued along their lines. The two support faces share the
restored edge, and the end faces lose the curved section. Their affine
parameter domains grow if the restored trims extend past their old bounds.

The supported case has four distinct planar neighbors, straight contact
rails, and one straight continuation at each of the four former corners.
Four-sided rounds with curved support continuations and approximate
removal remain open.

The `fillet-removal` fixture runs both the default and exact-only modes of
WR-606 against the pinned SolidCore revision. It records topology, vertices,
area, volume, and mesh incidence before and after removal. TUnit checks the
restored shared edge, the box's analytic area and volume, Record trim
validation, STEP closure, and a welded mesh. Additional managed cases
exercise rigid placement, a linear-radius conical round, and refusal when
the selected face is planar.

## Ring fillets

The WR-605 path identifies two closed rails on coaxial analytic supports.
It intersects the supports in a meridian plane and uses the intersection
nearest the rails to make the sharp circular edge. The two rail vertices
merge into one. A planar support projects the new circle into its chart,
and a revolved support extends its exact spline meridian to the new rim.
A straight or circular seam continues along its isoparametric curve.
Both faces share the new edge with corresponding trim parameters.

This path supports compatible coaxial plane, cylinder, cone, sphere, and
torus charts. The rail vertices share an azimuth, and each adjacent
revolved face may have one meridian seam at its rail vertex.

The `ring-removal` fixture replays the rounded foot of the boss, its
caller-named copy, and the rings beside spherical and toroidal seams.
Regenerate the three rounded STEP sources by setting
`TEDTOOLKIT_RING_REMOVAL_SOURCE_DIRECTORY` to an existing directory
before capturing the fixture. TUnit compares the input and restored
topology, vertices, exact area and volume, both trim lifts of the
restored circle, AP242 exchange, and welded mesh incidence. The copied
boss case also exercises rigid placement in C#.

## Planar sections of spline extrusions

For a fillet joining a plane to a closed spline extrusion, the builder
verifies the extrusion's constant translation from its control net.
Each generator meets the plane at an affine function of the profile
point. Applying that projection to the control polygon preserves the
closed spline and its weights. For a sloped cut, the trim on the
extrusion is the rational graph of the intersection in the existing
surface coordinates. Its homogeneous U numerator is the product of the
spline's weight function and the linear parameter. The existing
surface net and its straight seam continue to the cut as needed.

The `ring-removal` fixture also compares horizontal and inclined
elliptic bosses and a closed polynomial cubic boss. The managed cases
check the sharp edge against independent profile equations, integrate
the restored area and volume from the profile, and verify both trim
lifts, AP242 exchange and welded meshes. A cropped and rigidly placed
wall exercises continuation beyond its original spline domain. The
fixture source regeneration command also exports these rounded
extrusions.

General surface intersections and freeform seam continuation remain
open.
