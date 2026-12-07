using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class SweptRoundCornerTests
{
    private static readonly Point3d BossCorner = new(15, 10, 10);
    private static readonly Point3d BossPole = new(15, 10, 11);

    /// <summary>Returns one exact horn-torus patch whose section IDs follow the caller's edge order.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_prepare_the_swept_turn_between_the_boss_foot_rounds(bool reverse)
    {
        // Native rounds_turn_round_a_boss_edge_mitred_or_swept uses four copies of this turn.
        var source = Boss();
        var before = Save(source);
        var vertex = PickVertex(source, BossCorner);
        var first = PickEdge(source, new(20, 10, 10));
        var second = PickEdge(source, new(15, 15, 10));
        var side = PickEdge(source, new(15, 10, 12.5));
        if (reverse)
            (first, second) = (second, first);

        var success = source.TryCreateSweptRoundCorner(vertex, new(first, 1), new(second, 1), out var candidate, out var refusal);
        await Assert.That(success).IsTrue();
        await Assert.That(refusal.Kind).IsEqualTo(BrepSweptRoundRefusalKind.None);
        var patch = candidate!;
        await Assert.That(patch.SideEdge).IsEqualTo(side);
        await Assert.That(source.GetRadialEdgeUses(first).ToArray().Any(use => use.Face == patch.CommonFace)).IsTrue();
        await Assert.That(source.GetRadialEdgeUses(second).ToArray().Any(use => use.Face == patch.CommonFace)).IsTrue();
        await Assert.That(patch.Torus.MajorRadius).IsEqualTo(1);
        await Assert.That(patch.Torus.MinorRadius).IsEqualTo(1);
        await Assert.That(patch.Torus.Frame.Origin.OffsetFrom(BossPole).Length).IsLessThan(1e-10);
        await Assert.That(patch.Sheet.IsManifoldSolid).IsFalse();
        await Assert.That((patch.Sheet.Faces.Length, patch.Sheet.Edges.Length, patch.Sheet.Vertices.Length)).IsEqualTo((1, 3, 3));

        var record = BrepConverter.ToRecord(patch.Sheet);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces.Single().SurfaceLabel is TorusSurfaceRecord { MajorRadius: 1, MinorRadius: 1 }).IsTrue();
        var sheet = BrepConverter.ToKernel(record, validateTopology: true);
        var halfArc = Math.PI / 2;
        await Assert.That(sheet.GetSurfaceArea(1e-9)).IsEqualTo(halfArc * (halfArc - 1)).Within(1e-7);

        var diagonal = Math.Sqrt(.5);
        Point3d firstMiddle = new(15, 9 + diagonal, 11 - diagonal);
        Point3d secondMiddle = new(14 + diagonal, 10, 11 - diagonal);
        if (reverse)
            (firstMiddle, secondMiddle) = (secondMiddle, firstMiddle);
        await Assert.That(Midpoint(sheet, patch.FirstSection).OffsetFrom(firstMiddle).Length).IsLessThan(1e-10);
        await Assert.That(Midpoint(sheet, patch.SecondSection).OffsetFrom(secondMiddle).Length).IsLessThan(1e-10);
        await Assert.That(Midpoint(sheet, patch.CommonArc).OffsetFrom(new(15 - diagonal, 10 - diagonal, 10)).Length)
            .IsLessThan(1e-10);

        var face = sheet.Faces[0];
        var faceUse = new BrepFaceUse(new(0), face.FirstSideIsReversed);
        var midpoint = face.Surface.ActiveSurfaceBounds.Midpoint;
        var position = face.Surface.Evaluate(midpoint.X, midpoint.Y);
        var towardBall = new Point3d(15 - diagonal, 10 - diagonal, 11).OffsetFrom(position);
        await Assert.That(sheet.TryGetFaceNormalAtUv(faceUse, midpoint, out var normal)).IsTrue();
        await Assert.That(normal.Direction.Dot(towardBall)).IsEqualTo(1).Within(1e-9);
        var (spatial, poles, gap) = MeasureTrimLifts(sheet, faceUse);
        await Assert.That((spatial, poles)).IsEqualTo((3, 1));
        await Assert.That(gap).IsLessThan(1e-10);
        await Assert.That(Save(source)).IsEqualTo(before);
    }

    /// <summary>Identifies the sharp concave upright edge that blocks the turn at the pocket floor.</summary>
    [Test]
    public async Task Should_identify_the_blocking_side_edge_and_its_minimum_radius()
    {
        var pocket = Pocket();
        var original = Save(pocket);
        var vertex = PickVertex(pocket, new(10, 10, 5));
        var first = PickEdge(pocket, new(20, 10, 5));
        var second = PickEdge(pocket, new(10, 15, 5));
        var side = PickEdge(pocket, new(10, 10, 7.5));

        await Assert.That(pocket.TryCreateSweptRoundCorner(vertex, new(first, 1), new(second, 1), out var patch, out var refusal))
            .IsFalse();
        await Assert.That(patch).IsNull();
        await Assert.That(refusal.Kind).IsEqualTo(BrepSweptRoundRefusalKind.SharpSideEdge);
        await Assert.That(refusal.SideEdge).IsEqualTo((BrepEdgeId?)side);
        await Assert.That(refusal.LeastRadius).IsEqualTo((double?)1);
        await Assert.That(Save(pocket)).IsEqualTo(original);
    }

    /// <summary>Reports different constant radii before examining room past the side edge.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_unequal_radii_before_the_sharp_edge_check(bool pocket)
    {
        var source = pocket ? Pocket() : Boss();
        var vertex = PickVertex(source, pocket ? new(10, 10, 5) : BossCorner);
        var first = PickEdge(source, pocket ? new(20, 10, 5) : new(20, 10, 10));
        var second = PickEdge(source, pocket ? new(10, 15, 5) : new(15, 15, 10));

        await Assert.That(source.TryCreateSweptRoundCorner(vertex, new(first, 1), new(second, 1.5), out var patch, out var refusal))
            .IsFalse();
        await Assert.That(patch).IsNull();
        await Assert.That(refusal).IsEqualTo(new BrepSweptRoundRefusal(BrepSweptRoundRefusalKind.UnequalRadii));
    }

    /// <summary>Refuses a turn whose pole would lie beyond the upright edge or whose selection repeats an edge.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_short_upright_or_repeated_guide(bool repeat)
    {
        var source = Boss(repeat ? 5 : .75);
        var vertex = PickVertex(source, BossCorner);
        var first = PickEdge(source, new(20, 10, 10));
        var second = repeat ? first : PickEdge(source, new(15, 15, 10));

        await Assert.That(source.TryCreateSweptRoundCorner(vertex, new(first, 1), new(second, 1), out var patch, out var refusal))
            .IsFalse();
        await Assert.That(patch).IsNull();
        await Assert.That(refusal.Kind).IsEqualTo(BrepSweptRoundRefusalKind.UnsupportedCorner);
    }

    private static (int Spatial, int Poles, double Gap) MeasureTrimLifts(Brep sheet, BrepFaceUse use)
    {
        var spatial = 0;
        var poles = 0;
        var gap = 0d;
        var face = sheet.GetFace(use.Face);
        foreach (var loop in face.Loops)
        for (var i = 0; i < sheet.GetLoop(loop).TrimCount; i++)
        {
            var trim = sheet.GetLoopTrim(use, loop, i);
            if (trim.Edge.HasValue)
                spatial++;
            else if (trim.SingularVertex.HasValue)
                poles++;
            foreach (var t in new[] { 0d, .23, .68, 1d })
            {
                var point = trim.Edge is { } edge
                    ? sheet.EvaluateEdgeUse(new(edge, trim.IsReversed, trim.ParameterCurve), t)
                    : sheet.GetVertex(trim.SingularVertex!.Value).Point;
                var uv = sheet.EvaluateParameterTrim(trim, t);
                gap = Math.Max(gap, face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length);
            }
        }
        return (spatial, poles, gap);
    }

    private static Brep Boss(double height = 5) => Brep.Boolean(Box(default, 40, 30, 10),
        Box(BossCorner, 10, 10, height), BrepBooleanOperation.Union);

    private static Brep Pocket() => Brep.Boolean(Box(default, 40, 30, 10),
        Box(new(10, 10, 5), 20, 10, 6), BrepBooleanOperation.Difference);

    private static Brep Box(Point3d origin, double length, double width, double height)
    {
        if (!Frame3d.TryCreateFromStep(origin, new(0, 0, 1), new(1, 0, 0), out var frame))
            throw new InvalidOperationException("Cannot construct the world-aligned box frame.");
        return BrepPrimitives.CreateBox(frame, length, width, height);
    }

    private static BrepEdgeId PickEdge(Brep body, Point3d midpoint) => new(Enumerable.Range(0, body.Edges.Length)
        .Single(index => Midpoint(body, new(index)).OffsetFrom(midpoint).Length < 1e-8));

    private static BrepVertexId PickVertex(Brep body, Point3d point) => new(Enumerable.Range(0, body.Vertices.Length)
        .Single(index => body.GetVertex(new(index)).Point.OffsetFrom(point).Length < 1e-8));

    private static Point3d Midpoint(Brep body, BrepEdgeId id)
    {
        var edge = body.GetEdge(id);
        return edge.Curve.Evaluate(edge.Interval.Midpoint);
    }

    private static string Save(Brep body) => JsonSerializer.Serialize(BrepConverter.ToRecord(body));
}
