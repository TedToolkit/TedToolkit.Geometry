using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class IntersectCurveTests
{
    /// <summary>Verifies portable curve inputs, overlap trimming, and combined face witnesses at a shared edge.</summary>
    [Test]
    [Arguments("through")]
    [Arguments("edge")]
    [Arguments("overlap")]
    [Arguments("disjoint")]
    public async Task Should_match_the_pinned_curve_hits(string scenario)
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2);
        var line = scenario switch
        {
            "edge" => new LineSegment3d(new(0, 0, -1), new(0, 0, 3)),
            "overlap" => new(new(.25, 1, 0), new(1.75, 1, 0)),
            "disjoint" => new(new(3, 1, -1), new(3, 1, 3)),
            _ => new(new(.5, 1, -1), new(.5, 1, 3)),
        };
        var hit = BrepOperations.IntersectCurve(BrepConverter.ToRecord(body), CurveConverter.ToRecord(line));
        var native = (await CurvatureSampleReference.Read())[$"brep-curve-{scenario}"];
        await IntersectBoundaryTests.CheckSpatialGeometry(hit.Overlaps.ToArray().Select(g => (g.Representative.SourceCurve, g.Representative.CurveParameters)).ToArray(),
            hit.Points.ToArray().Select(g => g.Representative.CurvePoint).ToArray(), native);
        if (scenario == "edge")
            await Assert.That(hit.Overlaps[0].Witnesses.Length).IsEqualTo(2);
    }
}
