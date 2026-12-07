namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("d-prism", 0)]
    [Arguments("d-prism", 1)]
    [Arguments("d-prism", 2)]
    [Arguments("knife-edge", 0)]
    public async Task Should_prepare_native_curved_stations_and_fill_from_the_unrounded_solid(string name, int placement)
    {
        var native = await ReadCurvedGraphFixture();
        var stations = native[$"{name}-stations"];
        var tolerance = native[$"{name}-tolerance"][0];
        var (body, corner) = CreateRawCurvedFixture(name);
        var (vertex, selected) = ReadRawCurvedSelection(body, corner, name);

        var movement = placement switch
        {
            1 => Transform3d.Identity.Rotate(new(2, -1, 1), .61).Translate(new(-23, 35, 8)),
            2 => Transform3d.Identity.Translate(new(2e3, 2e3, 2e3)),
            _ => Transform3d.Identity,
        };
        body = body.Transform(movement);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body, vertex, selected, tolerance,
            out var actual, useSetbackRule: true)).IsTrue();
        for (var i = 0; i < selected.Length; i++)
        {
            await Assert.That(actual!.Distances[i].Minimum).IsEqualTo(stations[3 * i]).Within(3e-9);
            await Assert.That(actual.Rooms[i]).IsEqualTo(stations[3 * i + 1]).Within(3e-9);
            await Assert.That(actual.Setbacks[i]).IsEqualTo(stations[3 * i + 2]).Within(3e-9);
        }

        var (_, recorded) = ReadCurvedGraphInputs(native, name, movement);
        var expectedRounds = recorded.Select(round => (Round: round, Section: SetbackCorner.ReadEndSection(round, 1))).ToArray();
        var matches = new HashSet<int>();
        foreach (var round in actual!.Rounds)
        {
            var section = SetbackCorner.ReadEndSection(round, 1);
            var start = section.Position.Evaluate(0);
            var end = section.Position.Evaluate(1);
            var expect = Enumerable.Range(0, expectedRounds.Length).Single(i =>
                Ends(expectedRounds[i].Section.Position, start, end) || Ends(expectedRounds[i].Section.Position, end, start));
            await Assert.That(matches.Add(expect)).IsTrue();
            var (expectedRound, expected) = expectedRounds[expect];
            var reverse = !Ends(expected.Position, start, end);
            foreach (var v in new[] { 0, .125, .5, .875, 1 })
            {
                var nativeV = reverse ? 1 - v : v;
                var position = section.Position.Evaluate(v);
                await Assert.That(position.OffsetFrom(expected.Position.Evaluate(nativeV)).Length).IsLessThan(2e-8);
                await Assert.That(TowardCorner(section, round.CornerAbove, v).AngleTo(
                    TowardCorner(expected, expectedRound.CornerAbove, nativeV))).IsLessThan(2e-8);
            }
        }
        await Assert.That(actual.RoundLabels.Count(label => label is TorusFaceLabel)).IsEqualTo(1);
        await Assert.That(actual.RoundLabels.Count(label => label is CylinderFaceLabel)).IsEqualTo(2);
        var fill = actual.CurvedFill;
        await Assert.That(fill).IsNotNull();
        await Assert.That(fill!.Degree).IsEqualTo((int)native[$"{name}-degree"][0]);
        var wanted = Enumerable.Range(0, 3).Select(i => MixedCornerReference.ReadRound(native[$"{name}-patch-{i}"]).Transform(movement)).ToArray();
        foreach (var patch in fill.Patches.Take(3))
        {
            var start = patch.Evaluate(0, 0);
            var match = wanted.Single(other => other.Evaluate(0, 0).OffsetFrom(start).Length < tolerance ||
                    other.Evaluate(0, 1).OffsetFrom(start).Length < tolerance);
            var reverse = match.Evaluate(0, 0).OffsetFrom(start).Length >= tolerance;
            foreach (var u in new[] { .2, .5, 1 })
            foreach (var v in new[] { .15, .5, .85 })
            {
                var observed = patch.EvaluateJet(u, v);
                var expected = match.EvaluateJet(u, reverse ? 1 - v : v);
                await Assert.That(observed.Position.OffsetFrom(expected.Position).Length).IsLessThan(4e-6);
                await Assert.That(observed.DerivativeU.Subtract(expected.DerivativeU).Length).IsLessThan(3e-5);
            }
        }
        double[] tooShort = [stations[0] - .02, stations[5], stations[8]];
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body, vertex, selected, tolerance, out var refused, tooShort)).IsFalse();
        await Assert.That(refused).IsNull();

        static bool Ends(HomogeneousBSplineCurve curve, Point3d a, Point3d b) =>
            curve.Evaluate(0).OffsetFrom(a).Length < 2e-8 && curve.Evaluate(1).OffsetFrom(b).Length < 2e-8;
    }

    private static Vector3d TowardCorner(SetbackEndSection section, bool above, double parameter)
    {
        var h = section.First.EvaluateHomogeneous(parameter);
        var p = section.Position.Evaluate(parameter).OffsetFrom(default);
        return h.Numerator.Subtract(p.Scale(h.Weight)).Scale(above ? 1 : -1);
    }

    private static (BrepVertexId Vertex, BrepEdgeRound[] Edges) ReadRawCurvedSelection(Brep body, Point3d corner, string name)
    {
        var vertex = new BrepVertexId(Enumerable.Range(0, body.Vertices.Length)
            .Single(i => body.Vertices[i].Point.OffsetFrom(corner).Length < 1e-8));
        var selected = new BrepEdgeRound[3];
        double[] radii = name is "shallow-d-prism" or "bored-d-prism" ? [1, 1.5, 2] : [2, 2.5, 3];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if (edge.StartVertex != vertex && edge.EndVertex != vertex)
                continue;
            var mid = edge.Curve.Evaluate(edge.Interval.Midpoint);
            var vertical = Math.Abs(mid.Z - corner.Z) > 1e-8;
            var slot = name == "knife-edge"
                ? vertical ? 2 : Math.Abs(mid.Y - corner.Y) < 1e-8 ? 0 : 1
                : vertical ? 1 : Math.Abs(mid.X - corner.X) < 1e-8 ? 0 : 2;
            selected[slot] = new(new(i), radii[slot]);
        }
        return (vertex, selected);
    }

    private static (Brep Body, Point3d Corner) CreateRawCurvedFixture(string name)
    {
        if (name != "knife-edge")
        {
            var flat = name == "shallow-d-prism" ? 8 : 4;
            var height = name == "shallow-d-prism" ? 20 : 10;
            const double radius = 10;
            var angle = Math.Acos(flat / radius);
            var y = Math.Sqrt(radius * radius - flat * flat);
            var arc = new CircularArc3d(new(Frame3d.Identity, radius), angle, Math.Tau - angle);
            return (BrepPrimitives.CreateLinearSweep(
                [SegmentSpline(new(flat, -y, 0), new(flat, y, 0)), arc.ToBSplineCurve()], Axes[2], height), new(flat, y, height));
        }
        const double bladeHeight = 10;
        const double wall = 21;
        const double tip = 62d + 1d / 6;
        var start = new Point3d(0, -wall, 0);
        var front = new Point3d(tip - wall, -wall, 0);
        var back = new Point3d(0, 0, 0);
        var end = new Point3d(tip, 0, 0);
        var frame = Frame3d.Identity.Translate(new(tip, -wall, 0));
        var wallArc = new CircularArc3d(new(frame, wall), Math.PI / 2, Math.PI).ToBSplineCurve().Reverse();
        return (BrepPrimitives.CreateLinearSweep([SegmentSpline(start, front), wallArc, SegmentSpline(end, back), SegmentSpline(back, start)],
            Axes[2], bladeHeight), new(front.X, front.Y, bladeHeight));

        static BSplineCurve SegmentSpline(Point3d a, Point3d b) => new LineSegment3d(a, b).ToBSplineCurve();
    }
}
