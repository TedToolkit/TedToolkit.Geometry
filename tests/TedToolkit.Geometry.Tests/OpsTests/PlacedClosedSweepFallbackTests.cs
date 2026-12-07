using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PlacedClosedSweepFallbackTests
{
    [Test]
    [Arguments(1.9, 36, 72, 36)]
    [Arguments(2.0, 32, 60, 28)]
    public async Task An_invalid_fitted_closed_follow_sweep_uses_valid_sewn_walls_without_caps(
        double width, int faces, int edges, int vertices)
    {
        // Source: a_closed_sweep_whose_inner_edge_lies_on_the_corner_centres_is_a_solid.
        var result = BrepOperations.SweepPlaced(Section(width), RoundedRectangle(), SweepTransport.Follow, capEnds: true);
        await Assert.That(result.Route).IsEqualTo(SweepRoute.Segmented);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result.Body, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((faces, edges, vertices));
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue();
        await Assert.That(report.Findings).IsEmpty();
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(2 * width * (104 + 4 * Math.PI)).Within(1e-8);

        var start = new Point3d(2, -12, 1);
        await Assert.That(result.Placements.Start.Transform(start).OffsetFrom(start).Length).IsLessThan(1e-12);
        await Assert.That(result.Placements.Middle.Transform(start).OffsetFrom(new(-2, 12, 1)).Length).IsLessThan(1e-12);
        await Assert.That(result.Placements.End.Transform(start).OffsetFrom(start).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task An_ordinary_closed_spline_path_keeps_its_fitted_follow_route()
    {
        // Already captured as sweep-placed-follow-closed in geometric_queries.solidcore.json.
        var profile = new CircleRecord(new(0, .25, .1), new(0, 1, 0), new(0, 0, 1), .35);
        var path = new SplineCurveRecord(5,
            [default, new(4, 0, 0), new(6, 6, 2), new(-4, 6, 4), new(-4, 0, 0), default],
            [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1], []);
        var result = BrepOperations.SweepPlaced([profile], [new(path, 0, 1)], SweepTransport.Follow);
        await Assert.That(result.Route).IsEqualTo(SweepRoute.Curve);
        await Assert.That(BrepConverter.ToKernel(result.Body, validateTopology: true).IsManifoldSolid).IsTrue();
    }

    private static CurveRecord[] Section(double width)
    {
        Coordinate3 outer = new(0, -10 - width, 0);
        Coordinate3 inner = new(0, -10 + width, 0);
        var topInner = inner with { Z = 1 };
        var topOuter = outer with { Z = 1 };
        return
        [
            new SegmentRecord(outer, inner), new SegmentRecord(inner, topInner),
            new SegmentRecord(topInner, topOuter), new SegmentRecord(topOuter, outer)
        ];
    }

    private static SweepCurveRange[] RoundedRectangle() =>
    [
        Line(new(0, -10, 0), new(18, -10, 0)),
        Arc(new(18, -8, 0), new(0, -1, 0)),
        Line(new(20, -8, 0), new(20, 8, 0)),
        Arc(new(18, 8, 0), new(1, 0, 0)),
        Line(new(18, 10, 0), new(-18, 10, 0)),
        Arc(new(-18, 8, 0), new(0, 1, 0)),
        Line(new(-20, 8, 0), new(-20, -8, 0)),
        Arc(new(-18, -8, 0), new(-1, 0, 0)),
        Line(new(-18, -10, 0), new(0, -10, 0))
    ];

    private static SweepCurveRange Line(Coordinate3 start, Coordinate3 end) =>
        new(new SegmentRecord(start, end), 0, 1);

    private static SweepCurveRange Arc(Coordinate3 center, Coordinate3 radial) =>
        new(new CircleRecord(center, radial, new(-radial.Y, radial.X, 0), 2), 0, Math.PI / 2);
}
