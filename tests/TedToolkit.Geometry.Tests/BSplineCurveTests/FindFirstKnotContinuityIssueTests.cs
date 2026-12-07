namespace TedToolkit.Geometry.Tests;

internal sealed class FindFirstKnotContinuityIssueTests
{
    /// <summary>Compares native interior knot reports and verifies that the spatial edge query carries the same witness.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    public async Task Should_match_the_native_spatial_knot_findings(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"spline-interior-knot-{scenario}"];
        var curve = MakeCurve(scenario);
        var issue = curve.FindFirstKnotContinuityIssue();
        var wire = new Brep([new(curve.Evaluate(0)), new(curve.Evaluate(1))],
            [new(curve, new(0, 1), new(0), new(1))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var edge = wire.CheckEdgeGeometry(new(0));

        var expected = (int)native[0] switch
        {
            2 => BSplineKnotIssueKind.FullMultiplicity,
            6 => BSplineKnotIssueKind.StationaryTangent,
            8 => BSplineKnotIssueKind.Kink,
            _ => (BSplineKnotIssueKind?)null,
        };
        await Assert.That(issue?.Kind).IsEqualTo(expected);
        await Assert.That(edge.KnotIssue).IsEqualTo(issue);
        await Assert.That((edge.Issues & BrepEdgeGeometryIssues.IrregularSplineKnot) != 0).IsEqualTo(expected.HasValue);
        if (issue is { } found)
        {
            await Assert.That(found.Parameter).IsEqualTo(native[1]);
            if (expected == BSplineKnotIssueKind.StationaryTangent)
                await Assert.That(found.Side).IsEqualTo(native[3] == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (expected == BSplineKnotIssueKind.Kink)
                await Assert.That(found.DirectionCosine!.Value).IsEqualTo(native[2]).Within(1e-12);
        }
    }

    /// <summary>Checks that a canceled scan stops even for a simple spline.</summary>
    [Test]
    public async Task Should_cancel_before_collecting_knots()
    {
        var curve = MakeCurve(0);
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => curve.FindFirstKnotContinuityIssue(cancellation.Token)).Throws<OperationCanceledException>();
    }

    private static BSplineCurve MakeCurve(int scenario)
    {
        var degree = scenario is 2 or 3 or 4 ? 2 : 1;
        Point3d[] points = scenario switch
        {
            0 => [new(0, 0, 0), new(1, 0, 0), new(3, 0, 0)],
            2 => [new(0, 0, 0), new(1, 0, 0), new(1, 0, 0), new(1.5, 0, 0), new(2, 0, 0)],
            3 => [new(0, 0, 0), new(.5, 0, 0), new(1, 0, 0), new(1, 0, 0), new(2, 0, 0)],
            4 => [new(0, 0, 0), new(1, 0, 0), new(1, 1, 0), new(2, 2, 0)],
            5 => [new(0, 0, 0), new(1, 0, 0), new(5, 0, 0), new(6, 0, 0)],
            7 => [new(0, 0, 0), new(1e-6, 0, 0), new(1e-6, 1e-6, 0)],
            _ => [new(0, 0, 0), new(1, 0, 0), new(1, 1, 0)],
        };
        double[] knots = scenario switch
        {
            2 or 3 => [0, 0, 0, .5, .5, 1, 1, 1],
            4 => [0, 0, 0, .5, 1, 1, 1],
            5 => [0, 0, .5, .5, 1, 1],
            _ => [0, 0, .5, 1, 1],
        };
        return BSplineCurve.FromControlNet(degree, points, knots, scenario == 6 ? [1, .7, 1] : []);
    }
}
