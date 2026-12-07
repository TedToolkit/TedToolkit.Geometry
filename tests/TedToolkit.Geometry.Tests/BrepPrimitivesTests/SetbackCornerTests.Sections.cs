namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("cylinder", false)]
    [Arguments("cone", false)]
    [Arguments("sphere", false)]
    [Arguments("cylinder", true)]
    [Arguments("cone", true)]
    [Arguments("sphere", true)]
    public async Task Should_keep_the_setback_trace_on_the_native_cutting_plane_and_quadric(string kind, bool moved)
    {
        var native = await ReadFixture();
        var row = native[$"setback-section-{kind}"];
        var transform = moved ? Transform3d.Identity.Rotate(new(2, -1, 1), .61).Translate(new(-23, 35, 8)) : Transform3d.Identity;
        if (!Frame3d.TryCreateFromStep(transform.Transform(default(Point3d)), transform.Transform(Axes[2]),
                transform.Transform(Axes[0]), out var frame))
            throw new InvalidOperationException("The test support frame is invalid.");
        ISurface3d geometry = kind switch
        {
            "cylinder" => new CylinderSurface3d(frame, 10),
            "cone" => new ConeSurface3d(frame, 4, Math.Atan(.4)),
            _ => new SphereSurface3d(frame, 8),
        };
        var face = new SetbackFace(geometry, frame.XAxis);
        var normal = transform.Transform(Vector(row, 0));
        var start = transform.Transform(Vector(row, 3).AsPoint());
        var end = transform.Transform(Vector(row, row.Length - 3).AsPoint());
        await Assert.That(SetbackSectionTrace.TryCreate(face, normal, start, end, 1e-8, out var trace)).IsTrue();
        await Assert.That(trace.Controls.Length).IsEqualTo(3);
        await Assert.That(trace.Controls[1].Weight).IsBetween(0d, 1d);
        var curve = SetbackFacePlane.Bezier(trace.Controls);
        await Assert.That(curve.TryToBSplineCurve(out var spline)).IsTrue();
        for (var i = 3; i < row.Length; i += 3)
        {
            var p = transform.Transform(Vector(row, i).AsPoint());
            await Assert.That(spline!.SolvePoint(p, new(SingleResult: true)).Single().Distance).IsLessThan(1e-8);
        }
        for (var i = 0; i <= 32; i++)
        {
            var (point, direction) = curve.EvaluateWithDerivative(i / 32d);
            var (height, outward) = face.GetSignedDistance(point);
            await Assert.That(Math.Abs(height)).IsLessThan(2e-12);
            await Assert.That(Math.Abs(point.OffsetFrom(start).Dot(normal))).IsLessThan(2e-12);
            await Assert.That(Math.Abs(direction.Dot(outward))).IsLessThan(2e-11);
        }
        await Assert.That(SetbackSectionTrace.TryCreate(face, normal, start, start, 1e-8, out _)).IsFalse();
        await Assert.That(SetbackSectionTrace.TryCreate(face, normal, start, end.Along(normal, .01), 1e-8, out _)).IsFalse();
    }

    [Test]
    public async Task Should_keep_a_cylindrical_ruling_as_a_line_and_refuse_an_ambiguous_half_turn()
    {
        var face = new SetbackFace(new CylinderSurface3d(Frame3d.Identity, 10), Axes[0]);
        var e = new Point3d(10, 0, 0);
        await Assert.That(SetbackSectionTrace.TryCreate(face, Axes[1], e, new(10, 0, 4), 1e-8, out var trace)).IsTrue();
        await Assert.That(trace.Controls.Length).IsEqualTo(2);
        await Assert.That(SetbackFacePlane.Bezier(trace.Controls).Evaluate(.5)).IsEqualTo(new Point3d(10, 0, 2));
        await Assert.That(SetbackSectionTrace.TryCreate(face, Axes[2], e, new(-10, 0, 0), 1e-8, out _)).IsFalse();
    }

    [Test]
    [Arguments(false, false, false)]
    [Arguments(true, false, false)]
    [Arguments(true, false, true)]
    [Arguments(false, true, false)]
    public async Task Should_prepare_both_straight_and_circular_rounds_on_the_native_d_prism(bool outside, bool reduced, bool moved)
    {
        var native = await ReadFixture();
        var row = native[outside ? "clearance-bore-outside" : "clearance-bore-inside"];
        var distance = reduced ? row[6] : row[3];
        var angle = Math.Atan2(6, 8);
        var guide = new CircularArc3d(new(Frame3d.Identity, 10), angle, Math.Tau - angle);
        var bore = new CircularArc3d(new(Frame3d.Identity.Translate(new(row[0], row[1], 0)), row[2]), 0, Math.Tau);
        var body = BrepPrimitives.CreateLinearSweep(
            [new LineSegment3d(new(8, -6, 0), new(8, 6, 0)).ToBSplineCurve(), guide.ToBSplineCurve(), bore.ToBSplineCurve()],
            Axes[2], 20);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var corner = new Point3d(8, 6, 20);
        var vertex = new BrepVertexId(Enumerable.Range(0, body.Vertices.Length)
            .Single(i => body.Vertices[i].Point.OffsetFrom(corner).Length < 1e-8));
        var selected = new List<BrepEdgeRound>();
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if (edge.StartVertex != vertex && edge.EndVertex != vertex)
                continue;
            var mid = edge.Curve.Evaluate(edge.Interval.Midpoint);
            var radius = mid.Z < 19 ? 1.5 : Math.Abs(mid.X - 8) <= 1e-8 ? 1 : 2;
            selected.Add(new(new(i), radius));
        }
        await Assert.That(selected.Count).IsEqualTo(3);
        var movement = moved ? Transform3d.Identity.Rotate(new(2, -1, 1), .61).Translate(new(-23, 35, 8)) : Transform3d.Identity;
        body = body.Transform(movement);
        var expected = row[5] == 1 || reduced;
        var success = ExactRoundBuilder.TryPrepareSetback(body, vertex, selected.ToArray(), row[4],
            out var prepared, [distance, distance, distance]);
        await Assert.That(success).IsEqualTo(expected);
        if (!expected)
            return;
        var result = prepared!;
        await Assert.That(result.Faces.Count(face => face.Surface is CylinderSurface3d)).IsEqualTo(1);
        if (reduced)
            return;
        var unmatched = result.Cycle.Select(side => side.Section.Position).ToList();
        for (var i = 0; i < result.Cycle.Length; i++)
        {
            var expectedSection = native[$"clearance-bore-end-{i}"];
            var start = movement.Transform(Vector(expectedSection, 0).AsPoint());
            var end = movement.Transform(Vector(expectedSection, 6).AsPoint());
            var found = unmatched.SingleOrDefault(section => MatchesEnds(section, start, end) || MatchesEnds(section, end, start));
            if (found is null)
                throw new InvalidOperationException($"Native section {i}: {start}, {end}. Unmatched managed sections: " +
                    string.Join("; ", unmatched.Select(section => $"{section.Evaluate(0)}, {section.Evaluate(.5)}, {section.Evaluate(1)}")));
            unmatched.Remove(found);
            var midpoint = movement.Transform(Vector(expectedSection, 3).AsPoint());
            await Assert.That(found.Evaluate(.5).OffsetFrom(midpoint).Length).IsLessThan(row[4]);
        }

        bool MatchesEnds(HomogeneousBSplineCurve section, Point3d a, Point3d b) =>
            section.Evaluate(0).OffsetFrom(a).Length < row[4] && section.Evaluate(1).OffsetFrom(b).Length < row[4];
    }
}
