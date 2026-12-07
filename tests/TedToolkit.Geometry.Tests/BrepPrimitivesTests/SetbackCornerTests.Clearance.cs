namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("near-clear", false)]
    [Arguments("near-refuse", false)]
    [Arguments("cross", false)]
    [Arguments("tangent", false)]
    [Arguments("far", false)]
    [Arguments("weight", false)]
    [Arguments("near-clear", true)]
    [Arguments("near-refuse", true)]
    [Arguments("cross", true)]
    [Arguments("tangent", true)]
    public async Task Should_compare_the_entire_curve_clearance_against_solidcore(string name, bool moved)
    {
        var native = await ReadFixture();
        var transform = moved
            ? Transform3d.Identity.Rotate(new(2, -1, 2), .61).Translate(new(-17, 25, 32))
            : Transform3d.Identity;
        var far = name is "far" or "weight";
        var circle = far ? new Circle3d(Frame3d.Identity.Translate(new(100, 0, 0)), 1) : new Circle3d(Frame3d.Identity, 10);
        var arc = new CircularArc3d(circle, 0, Math.PI / 2).ToBSplineCurve();
        var curved = Controls(arc, transform);
        if (name == "weight")
            curved[1] = curved[1] with { Weight = 0 };
        var offset = name switch { "cross" => -.001, "tangent" => 0, _ => .001 };
        var c = Math.Sqrt(2) * (10 + offset);
        var a = transform.Transform(far ? new Point3d(0, 0, 0) : new(c, 0, 0));
        var b = transform.Transform(far ? new Point3d(1, 1, 0) : new(0, c, 0));
        var line = Segment(a, b);
        var gap = name switch { "near-clear" => .0009, "near-refuse" => .0011, "cross" => 0, "tangent" => 1e-10, _ => 1e-6 };
        var expected = native[$"clearance-{name}"][0] == 1;
        await Assert.That(SetbackBoundaryClearance.IsClear(line, [SetbackBoundaryClearance.Enclose(curved)], gap)).IsEqualTo(expected);
        await Assert.That(SetbackBoundaryClearance.IsClear(curved, [SetbackBoundaryClearance.Enclose(line)], gap)).IsEqualTo(expected);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_distinguish_a_loop_held_by_the_native_d_prism_corner(bool outside)
    {
        var native = await ReadFixture();
        var row = native[outside ? "clearance-bore-outside" : "clearance-bore-inside"];
        var support = Face(new(0, 0, 20), Axes[2]);
        var frame = Frame3d.Identity.Translate(new(row[0], row[1], 20));
        var bore = new CircularArc3d(new(frame, row[2]), 0, Math.Tau);
        await Assert.That(SetbackPieceObstacle.TryCreate(new(bore, new(0, Math.Tau), null, null), row[4], out var obstacle)).IsTrue();
        var asked = CreatePiece(row[3], reversed: false);
        var expected = row[5] == 1 ? SetbackPieceDecision.Clear : SetbackPieceDecision.Blocked;
        await Assert.That(asked.Decide([obstacle!])).IsEqualTo(expected);
        await Assert.That(CreatePiece(row[3], reversed: true).Decide([obstacle!])).IsEqualTo(expected);
        if (!outside)
        {
            await Assert.That(row[6]).IsLessThan(row[3]);
            await Assert.That(CreatePiece(row[6], reversed: false).Decide([obstacle!])).IsEqualTo(SetbackPieceDecision.Clear);
        }

        SetbackCornerPiece CreatePiece(double setback, bool reversed)
        {
            var vertexAngle = Math.Atan2(6, 8);
            var railAngle = vertexAngle + setback / 10;
            var (sine, cosine) = Math.SinCos(railAngle);
            var corner = new Point3d(8, 6, 20);
            var station = new Point3d(8, 6 - setback, 20);
            var p = new Point3d(7, station.Y, 20);
            var q = new Point3d(8 * cosine, 8 * sine, 20);
            var arc = new CircularArc3d(new(Frame3d.Identity.Translate(new(0, 0, 20)), 10), vertexAngle, railAngle).ToBSplineCurve();
            var spring = SetbackCorner.CreateSpring(support, p, Axes[1], q, new(-sine, cosine, 0));
            HomogeneousPoint3d[][] sides =
            [
                Segment(corner, station), Segment(station, p), spring.FromFirst.Curve.ControlPoints.ToArray(),
                spring.FromSecond.Curve.Reverse().ControlPoints.ToArray(), Segment(q, arc.ControlPoints[^1]),
                Controls(arc.Reverse(), Transform3d.Identity),
            ];
            if (reversed)
            {
                Array.Reverse(sides);
                foreach (var side in sides)
                    Array.Reverse(side);
            }
            var piece = new SetbackCornerPiece(spring.Plane);
            foreach (var side in sides)
                if (!piece.TryAdd(side))
                    throw new InvalidOperationException("The D-prism fixture's corner boundary is invalid.");
            return piece;
        }
    }

    [Test]
    [Arguments(2.5, false)]
    [Arguments(5d, true)]
    public async Task Should_account_for_a_bore_loop_during_planar_setback_preparation(double center, bool expected)
    {
        Point3d[] outline = [new(0, 0, 0), new(16, 0, 0), new(16, 16, 0), new(0, 16, 0)];
        var curves = Enumerable.Range(0, 4)
            .Select(i => new LineSegment3d(outline[i], outline[(i + 1) % 4]).ToBSplineCurve()).ToList();
        var bore = new Circle3d(Frame3d.Identity.Translate(new(center, center, 0)), .15);
        curves.Add(new CircularArc3d(bore, 0, Math.Tau).ToBSplineCurve());
        var body = BrepPrimitives.CreateLinearSweep(curves.ToArray(), Axes[2], 16);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var vertex = new BrepVertexId(Enumerable.Range(0, body.Vertices.Length).Single(i => body.Vertices[i].Point == default));
        var edges = Enumerable.Range(0, body.Edges.Length).Where(i =>
            body.Edges[i].StartVertex == vertex || body.Edges[i].EndVertex == vertex).Select(i => new BrepEdgeRound(new(i), 2)).ToArray();
        await Assert.That(edges.Length).IsEqualTo(3);
        var actual = ExactRoundBuilder.TryPrepareSetback(body, vertex, edges, 1e-8, out var prepared, [6d, 6d, 6d]);
        await Assert.That(actual).IsEqualTo(expected);
        await Assert.That(prepared is not null).IsEqualTo(expected);
    }

    [Test]
    public async Task Should_refuse_an_edge_crossing_the_join_between_two_boundary_sides()
    {
        var piece = new SetbackCornerPiece(SetbackFacePlane.Create(Face(default, Axes[2]), default, new(1, 0, 0)));
        await Assert.That(piece.TryAdd(Segment(default, new(1, 0, 0)))).IsTrue();
        await Assert.That(piece.TryAdd(Segment(new(1, 1e-4, 0), new(1, 1, 0)))).IsTrue();
        await Assert.That(piece.TryAdd(Segment(new(1, 1, 0), new(0, 1, 0)))).IsTrue();
        await Assert.That(piece.TryAdd(Segment(new(0, 1, 0), default))).IsTrue();
        var a = new Point3d(.99, 5e-5, 0);
        var b = new Point3d(1.01, 5e-5, 0);
        var crossing = new SetbackPieceObstacle([SetbackBoundaryClearance.Enclose(Segment(a, b))], 1e-7, [a]);
        await Assert.That(piece.Decide([crossing])).IsEqualTo(SetbackPieceDecision.Undecided);
        var inside = new Point3d(.4, .5, 0);
        var contained = new SetbackPieceObstacle([SetbackBoundaryClearance.Enclose(Segment(inside, new(.6, .5, 0)))], 1e-7, [inside]);
        await Assert.That(piece.Decide([contained])).IsEqualTo(SetbackPieceDecision.Blocked);
    }

    [Test]
    public async Task Should_use_the_edge_interval_when_proving_clearance()
    {
        var spline = new BSplineCurve(2, [new(-10, 0, 0), new(0, 0, 0), new(10, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var side = Segment(new(0, -1, 0), new(0, 1, 0));
        var edge = new BrepEdge(spline, new(.75, 1), null, null);
        await Assert.That(SetbackPieceObstacle.TryCreate(edge, 1e-6, out var clipped)).IsTrue();
        await Assert.That(SetbackBoundaryClearance.IsClear(side, clipped!.Pieces, clipped.Gap)).IsTrue();
        await Assert.That(SetbackPieceObstacle.TryCreate(edge with { Interval = new(.4, .6) }, 1e-6, out var crossing)).IsTrue();
        await Assert.That(SetbackBoundaryClearance.IsClear(side, crossing!.Pieces, crossing.Gap)).IsFalse();
    }

    private static HomogeneousPoint3d[] Segment(Point3d a, Point3d b) =>
        [HomogeneousPoint3d.FromCartesian(a), HomogeneousPoint3d.FromCartesian(b)];

    private static HomogeneousPoint3d[] Controls(BSplineCurve curve, Transform3d transform)
    {
        var result = new HomogeneousPoint3d[curve.ControlPoints.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = HomogeneousPoint3d.FromCartesian(transform.Transform(curve.ControlPoints[i]), curve.Weights.IsEmpty ? 1 : curve.Weights[i]);
        return result;
    }
}
