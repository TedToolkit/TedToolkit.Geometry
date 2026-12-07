using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class StraightWedgeTests
{
    [Test]
    public async Task Should_measure_the_two_sides_of_the_pinned_cube_edge()
    {
        var cube = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var selected = Pick(cube, new(5, 0, 0));
        var record = BrepConverter.ToRecordWithRadialUses(cube);
        var original = JsonSerializer.Serialize(record);

        await Assert.That(cube.TryGetStraightWedge(selected, out var kernel)).IsTrue();
        await Assert.That(BrepOperations.TryGetStraightWedge(record, selected, out var wedge)).IsTrue();
        await Assert.That(wedge).IsEqualTo(kernel);
        await Assert.That(wedge.IsConcave).IsFalse();
        await CheckEndpoints(cube, selected, wedge);
        var sides = new[] { wedge.First, wedge.Second }.OrderBy(side => side.OutwardNormal.Y).ToArray();
        await CheckVector(sides[0].OutwardNormal, new(0, -1, 0));
        await CheckVector(sides[0].Into, new(0, 0, 1));
        await CheckVector(sides[1].OutwardNormal, new(0, 0, -1));
        await CheckVector(sides[1].Into, new(0, 1, 0));
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);
    }

    [Test]
    public async Task Should_reverse_the_intrinsic_direction_and_swap_the_support_order_together()
    {
        var cube = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var selected = Pick(cube, new(5, 0, 0));
        var edge = cube.GetEdge(selected);
        var edges = cube.Edges.ToArray();
        edges[selected.Index] = edge with
        {
            Curve = new LineSegment3d(edge.Curve.Evaluate(1), edge.Curve.Evaluate(0)),
            StartVertex = edge.EndVertex,
            EndVertex = edge.StartVertex,
        };
        var loops = Array.ConvertAll(cube.Loops.ToArray(), loop => new BrepLoop(
            Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).Select(trim => trim.Edge != selected ? trim : trim with
            {
                IsReversed = !trim.IsReversed,
                ParameterCurve = new NormalizedCurveSpan(trim.ParameterCurve, 1, 0),
            }).ToArray(), loop.Vertex));
        var reversed = new Brep(cube.Vertices.ToArray(), edges, loops, cube.Faces.ToArray(), cube.Shells.ToArray(), cube.Regions.ToArray());

        await Assert.That(cube.TryGetStraightWedge(selected, out var forward)).IsTrue();
        await Assert.That(reversed.TryGetStraightWedge(selected, out var backward)).IsTrue();
        await CheckEndpoints(reversed, selected, backward);
        await Assert.That(backward.StartVertex).IsEqualTo(forward.EndVertex);
        await Assert.That(backward.EndVertex).IsEqualTo(forward.StartVertex);
        await CheckVector(backward.Along, forward.Along.Scale(-1));
        await Assert.That(backward.First.Face).IsEqualTo(forward.Second.Face);
        await Assert.That(backward.Second.Face).IsEqualTo(forward.First.Face);
        await CheckVector(backward.First.OutwardNormal, forward.Second.OutwardNormal);
        await CheckVector(backward.Second.OutwardNormal, forward.First.OutwardNormal);
        await CheckVector(backward.First.Into, forward.Second.Into);
        await CheckVector(backward.Second.Into, forward.First.Into);
    }

    [Test]
    public async Task Should_measure_the_inside_wedge_on_the_pinned_l_prism()
    {
        var prism = CreateLPrism();
        var selected = Pick(prism, new(20, 20, 5));
        var record = BrepConverter.ToRecordWithRadialUses(prism);
        await Assert.That(BrepOperations.TryGetStraightWedge(record, selected, out var wedge)).IsTrue();
        await Assert.That(wedge.IsConcave).IsTrue();
        await CheckEndpoints(prism, selected, wedge);
        var sides = new[] { wedge.First, wedge.Second }.OrderBy(side => side.OutwardNormal.X).ToArray();

        // The wedge directions follow analytically from the two faces of the pinned L-section fixture.
        await CheckVector(sides[0].OutwardNormal, new(0, 1, 0));
        await CheckVector(sides[0].Into, new(1, 0, 0));
        await CheckVector(sides[1].OutwardNormal, new(1, 0, 0));
        await CheckVector(sides[1].Into, new(0, 1, 0));

        // The historical capture measures adjacent carried slabs, whose across-edge directions face the material.
        var archive = (await SolidCoreReference.ReadObservations("support_spatial_queries",
            "TEDTOOLKIT_SUPPORT_SPATIAL_QUERIES_REFERENCE"))["inner"];
        await Assert.That(archive[0]).IsEqualTo(2d);
        for (var i = 0; i < sides.Length; i++)
        {
            var offset = 1 + i * 12;
            await CheckVector(sides[i].OutwardNormal, new(archive[offset], archive[offset + 1], archive[offset + 2]));
            await CheckVector(sides[i].Into, new(-archive[offset + 3], -archive[offset + 4], -archive[offset + 5]));
            await Assert.That(wedge.End.OffsetFrom(wedge.Start).Length).IsEqualTo(archive[offset + 6]).Within(1e-9);
        }
    }

    [Test]
    public async Task Should_refuse_a_convex_edge_that_ends_at_another_concave_edge()
    {
        var prism = CreateLPrism();
        var rim = Pick(prism, new(30, 20, 10));
        var clear = Pick(prism, new(40, 0, 5));
        var record = BrepConverter.ToRecordWithRadialUses(prism);

        await Assert.That(prism.EdgesShareWedge([rim])).IsTrue();
        await Assert.That(BrepOperations.TryGetStraightWedge(record, rim, out var refused)).IsFalse();
        await Assert.That(refused).IsEqualTo(default(BrepStraightWedge));
        await Assert.That(BrepOperations.TryGetStraightWedge(record, clear, out var wedge)).IsTrue();
        await Assert.That(wedge.IsConcave).IsFalse();
    }

    [Test]
    public async Task Should_refuse_the_closed_circular_rim_of_a_cylinder()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 8);
        var rim = new BrepEdgeId(Enumerable.Range(0, cylinder.Edges.Length).First(i =>
        {
            var edge = cylinder.Edges[i];
            return edge.StartVertex.HasValue && edge.StartVertex == edge.EndVertex;
        }));
        var record = BrepConverter.ToRecordWithRadialUses(cylinder);

        await Assert.That(BrepOperations.TryGetStraightWedge(record, rim, out var wedge)).IsFalse();
        await Assert.That(wedge).IsEqualTo(default(BrepStraightWedge));
    }

    private static Brep CreateLPrism()
    {
        Point3d[] profile = [new(0, 0, 0), new(40, 0, 0), new(40, 20, 0), new(20, 20, 0), new(20, 40, 0), new(0, 40, 0)];
        var edges = Enumerable.Range(0, profile.Length)
            .Select(i => new LineSegment3d(profile[i], profile[(i + 1) % profile.Length]).ToBSplineCurve()).ToArray();
        return BrepPrimitives.CreateDraftSweep(edges, 10, 0);
    }

    private static BrepEdgeId Pick(Brep body, Point3d midpoint) => new(Enumerable.Range(0, body.Edges.Length).Single(i =>
    {
        var edge = body.GetEdge(new(i));
        return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length < 1e-8;
    }));

    private static async Task CheckEndpoints(Brep body, BrepEdgeId selected, BrepStraightWedge wedge)
    {
        var edge = body.GetEdge(selected);
        await Assert.That(wedge.Edge).IsEqualTo(selected);
        await Assert.That(wedge.StartVertex).IsEqualTo(edge.StartVertex!.Value);
        await Assert.That(wedge.EndVertex).IsEqualTo(edge.EndVertex!.Value);
        await Assert.That(wedge.Start).IsEqualTo(body.GetVertex(wedge.StartVertex).Point);
        await Assert.That(wedge.End).IsEqualTo(body.GetVertex(wedge.EndVertex).Point);
        await CheckVector(wedge.Along, wedge.End.OffsetFrom(wedge.Start).Scale(.1));

        var first = body.GetRadialEdgeUses(selected).ToArray().Single(use => use.Face == wedge.First.Face);
        var materialSide = body.Shells.ToArray().Where(shell => !body.GetRegion(shell.Region).IsVoid)
            .SelectMany(shell => shell.Faces.ToArray()).Single(side => side.Face == first.Face);
        await Assert.That(first.IsUpper ^ materialSide.IsReversed).IsFalse();
    }

    private static async Task CheckVector(Vector3d actual, Vector3d expected)
    {
        await Assert.That(actual.Subtract(expected).Length).IsLessThan(1e-9);
    }
}
