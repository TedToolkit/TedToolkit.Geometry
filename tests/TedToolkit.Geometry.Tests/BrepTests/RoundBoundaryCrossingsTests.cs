using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class RoundBoundaryCrossingsTests
{
    [Test]
    public async Task Should_find_the_crossing_on_the_planar_neighbor_once()
    {
        var cube = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, 10);
        var front = Enumerable.Range(0, cube.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var value = cube.GetEdge(id);
            return value.Curve.Evaluate(value.Interval.Midpoint).OffsetFrom(new(15, 0, 10)).Length < 1e-9;
        });
        var near = cube.GetRadialEdgeUses(front).ToArray();
        var top = near.Select(side => side.Face).Single(id => Math.Abs(cube.GetFace(id).Plane!.Normal.Z) > .5);
        var neighbor = near.Single(side => side.Face != top).Face;
        var native = await SolidCoreReference.ReadObservations("fillet_recognition", "TEDTOOLKIT_FILLET_RECOGNITION_REFERENCE");
        await HealingTopologyCases.CompareNumbers([cube.FindPlanarBoundaryCrossings(top).Length], native["regular-boundary"], "regular boundary");
        await HealingTopologyCases.CompareNumbers([cube.FindRoundBoundaryCrossings([neighbor]).Length == 0 ? 1 : 0],
            native["round-valid"], "regular round");

        var edges = cube.Edges.ToArray();
        var edge = edges[front.Index];
        var a = new Point3d(0, 0, 10);
        var b = new Point3d(30, 25, 10);
        var line = cube.GetVertex(edge.StartVertex!.Value).Point.X < 15 ? new LineSegment3d(a, b) : new LineSegment3d(b, a);
        edges[front.Index] = edge with { Curve = line, Interval = new(0, 1) };
        var body = new Brep(cube.Vertices.ToArray(), edges, cube.Loops.ToArray(), cube.Faces.ToArray(), cube.Shells.ToArray(), cube.Regions.ToArray());
        var crossings = body.FindPlanarBoundaryCrossings(top);
        await HealingTopologyCases.CompareNumbers([crossings.Length, .. crossings.SelectMany(hit => new[] { hit.Point.X, hit.Point.Y, hit.Point.Z })],
            native["crossed-boundary"], "crossed boundary");
        var fromNeighbor = body.FindRoundBoundaryCrossings([neighbor, neighbor]);
        await HealingTopologyCases.CompareNumbers([fromNeighbor.Length > 0 ? 1 : 0], native["round-refused"], "round refusal");
        await Assert.That(fromNeighbor.SequenceEqual(crossings)).IsTrue();
        await Assert.That(crossings.All(hit => hit.Face == top && (hit.FirstEdge == front || hit.SecondEdge == front))).IsTrue();

        var portable = BrepOperations.FindRoundBoundaryCrossings(BrepConverter.ToRecordWithRadialUses(body), [neighbor]);
        await Assert.That(portable.SequenceEqual(crossings)).IsTrue();

        var left = cube.GetVertex(edge.StartVertex!.Value).Point.X < 15;
        Point3d first = new(left ? 0 : 30, 0, 10);
        Point3d last = new(left ? 30 : 0, 0, 10);
        edges = cube.Edges.ToArray();
        edges[front.Index] = edge with { Curve = new BSplineCurve(2, [first, new(15, 50, 10), last], [0, 0, 0, 1, 1, 1]),
            Interval = new(0, 1) };
        var folded = new Brep(cube.Vertices.ToArray(), edges, cube.Loops.ToArray(), cube.Faces.ToArray(), cube.Shells.ToArray(), cube.Regions.ToArray());
        var curvedCrossings = folded.FindPlanarBoundaryCrossings(top).OrderBy(hit => hit.Point.X).ToArray();
        var nativeFold = native["folded-boundary"];
        await Assert.That(curvedCrossings.Length).IsEqualTo((int)nativeFold[0]);
        for (var i = 0; i < curvedCrossings.Length; i++)
        {
            var at = 1 + 3 * i;
            var expected = new Point3d(nativeFold[at], nativeFold[at + 1], nativeFold[at + 2]);
            await Assert.That(curvedCrossings[i].Point.OffsetFrom(expected).Length).IsLessThan(1e-5);
        }
    }

    [Test]
    public async Task Should_exclude_a_curved_support_and_honor_cancellation()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4);
        var wall = Enumerable.Range(0, cylinder.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => cylinder.GetFace(id).SurfaceLabel is CylinderFaceLabel);
        var native = await SolidCoreReference.ReadObservations("fillet_recognition", "TEDTOOLKIT_FILLET_RECOGNITION_REFERENCE");
        await HealingTopologyCases.CompareNumbers([cylinder.FindPlanarBoundaryCrossings(wall).Length], native["curved-boundary"], "curved boundary");
        await Assert.That(() => cylinder.FindRoundBoundaryCrossings([wall], new(canceled: true))).Throws<OperationCanceledException>();
    }
}
