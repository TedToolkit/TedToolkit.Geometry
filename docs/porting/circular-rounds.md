# Circular-spine rounds

`ExactRoundBuilder.TryCreateCircularRound` constructs a constant-radius
round from two oriented supports with equal-magnitude signed offsets.
Planes, circular cylinders, cones, spheres and ring tori can supply a
meridian when they share an axis. Rotational supports determine the
axis direction. For two spheres the direction joins their centers. For
a sphere and plane it follows the plane normal.

Each offset is a line or circle in the radial half-plane. The builder
intersects them there and chooses the station nearest the hint among
the crossings with positive radius. The hint also supplies the start
azimuth. The signed sweep fixes the travel direction. The feet of the
station on the original meridians give the start and end of the section
arc. Revolving this section makes the rational patch and the two
circular rails. The builder checks the homogeneous torus identity
over the full tensor net.

Both spline coordinates use a unit interval. U follows the centerline
and V crosses from the first rail to the second. A full turn emitted by
`CircularRoundPatch.ToBrep` uses one meridian edge twice, closes each rail
at its own vertex and remains an open sheet. Ring cases can use an
analytic STEP support. A regular local patch on a horn or spindle uses
its spline support and its pcurves. A section reaching or crossing the
axis requires separate singular topology. This constructor also requires
a regular offset meridian and a section angle less than a half turn.
[Point-spine rounds](point-rounds.md) cover an isolated crossing on a
collapsed offset.

The fixed Rust fixture classifies 12 cases using `classify_supports`
and `circle_spine_station`, then evaluates their toroidal points at known
physical angles. TUnit checks both roots of the sphere-cylinder and
torus-plane intersections, alternate offset signs, cone and sphere
supports, two coaxial tori, and a reversed sweep. It independently
checks signed offsets, coincident rail points and tangent normals.
A tilted and translated cone and plane verify placement invariance.
The full rim and local spindle tests verify STEP area, mesh incidence
and the expected annular or rectangular topology.
