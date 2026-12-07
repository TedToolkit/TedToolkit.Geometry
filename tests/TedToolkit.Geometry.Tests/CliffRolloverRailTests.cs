using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class CliffRolloverRailTests
{
    private const double Tolerance = 1e-6;

    [Test]
    [Arguments("forward", false, false, .5)]
    [Arguments("reverse", true, false, .5)]
    [Arguments("curved", false, true, .35)]
    [Arguments("missing-crossing", false, false, 1.3)]
    public async Task Should_follow_adjacent_faces_and_rebuild_the_rail_like_the_pinned_cliff_trimmer(
        string key, bool reverse, bool curved, double height)
    {
        var observations = await SolidCoreReference.ReadObservations("cliff_rollover_rail", "TEDTOOLKIT_CLIFF_ROLLOVER_RAIL_REFERENCE");
        var native = observations[key];
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var blend = MakeBlend(height, curved);
        var y = reverse ? 2d : 0d;
        var start = new Point3d(0, y, height);
        var end = new Point3d(0, 2 - y, height);
        var guide = FindTopUse(body, y);

        var built = body.TryCreateCliffRolloverRail(blend, guide, 3, start, end, out var output, reverse, Tolerance);

        await Assert.That(built).IsEqualTo(native[0] == 1).Because(key);
        if (!built)
        {
            await Assert.That(output).IsNull();
            return;
        }

        var rail = output!;
        await Assert.That(rail.Segments.Length).IsEqualTo((int)native[1]);
        await Assert.That(rail.Crossings.Length).IsEqualTo(2);
        for (var i = 0; i < rail.Crossings.Length; i++)
        {
            var crossing = rail.Crossings[i];
            var index = 2 + i * 4;
            await Assert.That(native[index]).IsEqualTo(1);
            await AssertNear(crossing.Point, ReadPoint(native, index + 1));
            await AssertNear(body.GetEdge(crossing.Edge).Curve.Evaluate(crossing.EdgeParameter), crossing.Point);
            await AssertNear(blend.Evaluate(crossing.BlendParameters.X, crossing.BlendParameters.Y), crossing.Point);
            var sideFaces = body.GetRadialEdgeUses(crossing.Edge).ToArray().Select(use => use.Face).ToArray();
            await Assert.That(sideFaces).Contains(rail.Segments[i].SideFace);
            await Assert.That(sideFaces).Contains(rail.Segments[i + 1].SideFace);
        }

        for (var i = 0; i < rail.Segments.Length; i++)
        {
            var (face, section) = rail.Segments[i];
            var side = body.GetFace(face).NurbsForm;
            var curve = section.Curve;
            var from = i == 0 ? start : rail.Crossings[i - 1].Point;
            var to = i == rail.Crossings.Length ? end : rail.Crossings[i].Point;
            await AssertNear(curve.Evaluate(curve.DomainStart), from);
            await AssertNear(curve.Evaluate(curve.DomainEnd), to);
            var previous = curve.DomainStart;
            for (var j = 0; j <= 8; j++)
            {
                var expected = ReadPoint(native, 10 + (i * 9 + j) * 3);
                // A fitted section and the Rust section may use different parameter spacing.
                var hit = curve.DropPoint(expected, new(CurvePointQuery.Intersect, Tolerance)).Solution;
                await Assert.That(hit).IsNotNull();
                await Assert.That(hit!.Value.Parameters.Min).IsGreaterThanOrEqualTo(previous);
                previous = hit.Value.Parameters.Min;
                await AssertNear(hit.Value.Point, expected);

                var t = Math.FusedMultiplyAdd(curve.DomainEnd - curve.DomainStart, j / 8d, curve.DomainStart);
                var p = curve.Evaluate(t);
                var a = section.FirstParameters.Evaluate(t);
                var b = section.SecondParameters.Evaluate(t);
                await AssertNear(blend.Evaluate(a.X, a.Y), p);
                await AssertNear(side.Evaluate(b.X, b.Y), p);
                var z = curved ? height + .06 * p.X * p.X : height;
                await Assert.That(p.Z).IsEqualTo(z).Within(2 * Tolerance);
            }
        }

        if (key == "forward")
        {
            var sheet = MakeSheet(blend, rail, start, end);
            var record = BrepConverter.ToRecord(sheet);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var restored = BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That(restored.CheckTopology()).IsEmpty();
            await Assert.That(restored.Vertices.Length).IsEqualTo(4);
            await Assert.That(restored.Edges.Length).IsEqualTo(4);
            await Assert.That(restored.Faces.Length).IsEqualTo(1);
            await Assert.That(restored.GetFaceArea(new(0))).IsEqualTo(6).Within(Tolerance);
        }
    }

    [Test]
    public async Task Should_refuse_a_guide_edge_with_no_radial_side_face()
    {
        var blend = MakeBlend(.5, false);
        var sheet = BrepPrimitives.CreateSurfaceSheet(blend, tolerance: Tolerance);
        var guide = sheet.GetRadialEdgeUses(new(0))[0];

        var built = sheet.TryCreateCliffRolloverRail(blend, guide, 3, new(0, 0, .5), new(0, 2, .5), out var rail);

        await Assert.That(built).IsFalse();
        await Assert.That(rail).IsNull();
    }

    private static Brep MakeSheet(BSplineSurface blend, CliffRolloverRail rail, Point3d start, Point3d end)
    {
        Point3d[] points = [start, .. rail.Crossings.Select(crossing => crossing.Point), end];
        var vertices = points.Select(point => new BrepVertex(point) { Tolerance = Tolerance }).ToArray();
        var edges = new BrepEdge[points.Length];
        var uses = new BrepEdgeUse[points.Length];
        for (var i = 0; i < rail.Segments.Length; i++)
        {
            var section = rail.Segments[i].Section;
            var curve = section.Curve;
            edges[i] = new(curve, new(curve.DomainStart, curve.DomainEnd), new(i), new(i + 1)) { Tolerance = Tolerance };
            uses[i] = new(new(i), false, section.FirstParameters);
        }
        var closure = new LineSegment3d(end, start).ToBSplineCurve();
        edges[^1] = new(closure, new(closure.DomainStart, closure.DomainEnd), new(vertices.Length - 1), new(0));
        uses[^1] = new(new(edges.Length - 1), false, new BSplineCurve(1, [new(0, 2, 0), default], [0, 0, 1, 1]));
        return new(vertices, edges, [new BrepLoop(uses)], [new(blend, [new(0)])],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], Tolerance);
    }

    internal static BrepEdgeUseReference FindTopUse(Brep box, double y)
    {
        var edge = Enumerable.Range(0, box.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = box.GetEdge(id);
            var p = box.GetVertex(edge.StartVertex!.Value).Point;
            var q = box.GetVertex(edge.EndVertex!.Value).Point;
            return p.Y == y && q.Y == y && p.Z == 1 && q.Z == 1;
        });
        return box.GetRadialEdgeUses(edge).ToArray().Single(use =>
        {
            var surface = box.GetFace(use.Face).NurbsForm;
            var domain = surface.ActiveSurfaceBounds;
            return surface.Evaluate(domain.Min.X, domain.Min.Y).Z == 1 &&
                surface.Evaluate(domain.Max.X, domain.Max.Y).Z == 1;
        });
    }

    private static BSplineSurface MakeBlend(double height, bool curved) => curved
        ? new(2, 1, [new(0, 0, height), new(0, 2, height), new(1.5, 0, height),
            new(1.5, 2, height), new(3, 0, .89), new(3, 2, .89)], [0, 0, 0, 3, 3, 3], [0, 0, 2, 2])
        : new PlanarSurface3d(new(0, 0, height), new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 3, 2));

    private static Point3d ReadPoint(double[] values, int i) => new(values[i], values[i + 1], values[i + 2]);

    private static async Task AssertNear(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(2 * Tolerance).Because($"{actual} vs {expected}");
}
