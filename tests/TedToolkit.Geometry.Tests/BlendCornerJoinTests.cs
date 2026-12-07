using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class BlendCornerJoinTests
{
    private const double Tolerance = 2e-5;
    private const double Tangency = Math.PI / 18;

    [Test]
    [Arguments("convex-near", .00115, true)]
    [Arguments("convex-in", .35, true)]
    [Arguments("convex-out", .375, true)]
    [Arguments("curved-in", .35, true)]
    [Arguments("concave-near", .00114, false)]
    [Arguments("concave-out", .00115, false)]
    [Arguments("unequal-down", .35, true)]
    [Arguments("unequal-reach", .35, true)]
    [Arguments("tilted", .35, true)]
    public async Task Should_match_the_corner_allowance_and_the_turn_decision(string key, double degrees, bool convex)
    {
        var reference = (await ReadReference())[key];
        var (body, joint, one, two) = MakePlate(degrees, convex, key == "tilted" ? .1 : 0, key == "curved-in");
        var shared = new[] { one.FirstFace, one.SecondFace }.Single(face => two.FirstFace == face || two.SecondFace == face);
        var down = key == "unequal-down" ? .99 : 1;
        var reach = key == "unequal-reach" ? .99 : 1;
        two = two with { FirstOffset = two.FirstFace == shared ? down : reach, SecondOffset = two.SecondFace == shared ? down : reach };

        var actual = body.GetBlendCornerJoinAllowance(joint, one, two, Tolerance, Tangency);
        var symmetric = body.GetBlendCornerJoinAllowance(joint, two, one, Tolerance, Tangency);
        await Assert.That(actual).IsEqualTo(symmetric);
        await Assert.That(actual.AngleRadians).IsEqualTo(reference[0]).Within(1e-14);
        await Assert.That(actual.UsesOverlapBound).IsEqualTo(reference[0] > reference[1]);
        var turn = degrees * (Math.PI / 180);
        await Assert.That(turn < actual.AngleRadians).IsEqualTo(turn < reference[0]);

        if (key is "convex-in" or "curved-in")
        {
            var portable = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
            var restored = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(portable)!);
            await Assert.That(restored.GetBlendCornerJoinAllowance(joint, one, two, Tolerance, Tangency)).IsEqualTo(actual);
        }
    }

    [Test]
    public async Task Should_use_the_first_order_limit_when_the_ring_or_radius_law_changes()
    {
        var observations = await ReadReference();
        var (body, joint, one, two) = MakePlate(.35, true);
        await Assert.That(body.CheckTopology()).IsEmpty();
        var baseline = body.GetBlendCornerJoinAllowance(joint, one, two, Tolerance, Tangency);
        await Assert.That(baseline.UsesOverlapBound).IsTrue();
        var altered = AddWireAt(body, joint);
        await Assert.That(altered.CheckTopology()).IsEmpty();
        var expandedRing = altered.GetBlendCornerJoinAllowance(joint, one, two, Tolerance, Tangency);
        var variable = body.GetBlendCornerJoinAllowance(joint, one, two, Tolerance, Tangency, offsetsCanVary: true);
        await Assert.That(expandedRing.UsesOverlapBound).IsFalse();
        await Assert.That(variable).IsEqualTo(expandedRing);
        await Assert.That(expandedRing.AngleRadians).IsEqualTo(observations["wrong-ring"][0]).Within(1e-14);
    }

    [Test]
    public async Task Should_enclose_straight_and_curved_offsets_and_refuse_unusable_bend_bounds()
    {
        var reference = await ReadReference();
        const double beta = 5.9e-5;
        var (sine, cosine) = Math.SinCos(beta);
        BlendJoinGap.EdgeBend flat = new(0, 1);
        BlendJoinGap.EdgeBend bent = new(.625, 1);
        foreach (var (key, gap) in new[]
        {
            ("straight-gap", BlendJoinGap.OverlapGap(1, 0, 1, 0, cosine, sine, flat, flat)),
            ("bent-gap", BlendJoinGap.OverlapGap(1, 0, 1, 0, cosine, sine, bent, flat)),
            ("unequal-gap", BlendJoinGap.OverlapGap(1, 0, .9, 0, 1, 0, flat, flat)),
            ("short-arc", BlendJoinGap.OverlapGap(1, 0, 1, 0, cosine, sine, flat with { ArcLength = 1e-6 }, flat)),
            ("folded-rail", BlendJoinGap.OverlapGap(1, 0, 1, 0, 1, 0, flat with { Curvature = 1 }, flat)),
        })
        {
            var expected = reference[key];
            await Assert.That(gap.HasValue).IsEqualTo(expected[0] == 1).Because(key);
            if (gap is { } bound)
            {
                await Assert.That(bound).IsGreaterThanOrEqualTo(expected[1] - expected[2]).Because(key);
                await Assert.That(bound).IsEqualTo(expected[1]).Within(3e-14).Because(key);
            }
        }

        var floor = 1 / cosine - 1;
        await Assert.That(BlendJoinGap.OverlapGap(1, 0, 1, 0, cosine, sine, bent, flat)!.Value).IsGreaterThan(floor);
        await Assert.That(BlendJoinGap.Sagitta(1, .499)!.Value).IsEqualTo(reference["sagitta"][0]).Within(1e-15);
        await Assert.That(BlendJoinGap.Sagitta(1, .51).HasValue).IsEqualTo(reference["sagitta"][1] == 0);
        await Assert.That(BlendJoinGap.RailCurvature(.25, 1)!.Value).IsEqualTo(reference["rail-curvature"][0]).Within(1e-15);
        await Assert.That(BlendJoinGap.RailCurvature(1, 1).HasValue).IsEqualTo(reference["rail-curvature"][1] == 0);
        await Assert.That(BlendJoinGap.OverlapGap(1, 0, 1, 0, new Interval(-1e-16, .01), 1, flat, flat)).IsNull();
    }

    private static (Brep Body, BrepVertexId Joint, BrepBlendEdgeOffsets First, BrepBlendEdgeOffsets Second)
        MakePlate(double kinkDegrees, bool convex, double draft = 0, bool curved = false)
    {
        var (sine, cosine) = Math.SinCos((convex ? -kinkDegrees : kinkDegrees) * (Math.PI / 180));
        var end = new Point3d(50 + 40 * cosine, 40 * sine - (curved ? .25 : 0), 0);
        Point3d[] points = [default, new(50, 0, 0), end, end.Along(new(sine, -cosine, 0), 30), new(0, -30, 0)];
        var curves = new BSplineCurve[points.Length];
        for (var i = 0; i < points.Length; i++)
            curves[i] = curved && i == 1
                ? new(2, [points[i], new(50 + 20 * cosine, 20 * sine, 0), end], [0, 0, 0, 1, 1, 1])
                : new LineSegment3d(points[i], points[(i + 1) % points.Length]).ToBSplineCurve();
        var direction = new Vector3d(0, draft, 1);
        _ = direction.TryNormalizeDirection(out var unit);
        var body = BrepPrimitives.CreateLinearSweep(curves, direction, 2);
        var start = FindVertex(points[0].Along(unit, 2));
        var joint = FindVertex(points[1].Along(unit, 2));
        var last = FindVertex(points[2].Along(unit, 2));
        return (body, joint, Between(start, joint), Between(joint, last));

        BrepVertexId FindVertex(Point3d point) => new(Enumerable.Range(0, body.Vertices.Length)
            .Single(i => body.GetVertex(new(i)).Point.OffsetFrom(point).Length < 1e-9));

        BrepBlendEdgeOffsets Between(BrepVertexId a, BrepVertexId b)
        {
            BrepEdgeId id = new(Enumerable.Range(0, body.Edges.Length).Single(i =>
            {
                var edge = body.GetEdge(new(i));
                return edge.StartVertex == a && edge.EndVertex == b || edge.StartVertex == b && edge.EndVertex == a;
            }));
            var uses = body.GetRadialEdgeUses(id);
            return new(id, uses[0].Face, 1, uses[1].Face, 1);
        }
    }

    private static Brep AddWireAt(Brep source, BrepVertexId joint)
    {
        var start = source.GetVertex(joint).Point;
        var end = start.Along(new(0, 0, 1), 1);
        var edge = new BrepEdge(new LineSegment3d(start, end), new(0, 1), joint, new(source.Vertices.Length));
        var shells = source.Shells.ToArray();
        var exterior = source.Regions[0].Shells[0].Index;
        var shell = shells[exterior];
        shells[exterior] = new(shell.Region, shell.Faces.ToArray(), [.. shell.WireEdges, new(source.Edges.Length)]);
        return new([.. source.Vertices, new(end)], [.. source.Edges, edge], source.Loops.ToArray(), source.Faces.ToArray(),
            shells, source.Regions.ToArray(), source.Tolerance);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("blend_join_gap", "TEDTOOLKIT_BLEND_JOIN_GAP_REFERENCE");
}
