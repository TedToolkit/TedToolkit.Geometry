using TedToolkit.Geometry.Tests.BSplineCurveTests;

namespace TedToolkit.Geometry.Tests.CurveSubdivisionsTests;

internal sealed class CreateExactSubdivisionTests
{
    private static readonly CurveSubdivisionOptions Options = new(.005, Math.PI / 18, KeepFullTree: true, ComputeParentData: true);

    /// <summary>Matches native conic decomposition in its exact spline parameterization.</summary>
    [Test]
    [Arguments("exact-circle")]
    [Arguments("exact-ellipse")]
    [Arguments("exact-hyperbola")]
    [Arguments("exact-parabola")]
    public async Task Should_build_exact_spans_over_the_modeled_conic_domain(string name)
    {
        var row = (await AnalyticCurveReference.Read())[name];
        await Assert.That(Frame3d.TryCreate(new(1, -2, 3), new(1, 0, 0), new(0, 1, 0), out var frame)).IsTrue();
        ICurve3d source = name switch
        {
            "exact-circle" => new Circle3d(frame, 3),
            "exact-ellipse" => new Ellipse3d(frame, 4, 2),
            "exact-hyperbola" => new Hyperbola3d(frame, 1.3, .65, new ParameterInterval(-.6, .9)),
            _ => new Parabola3d(frame, .625, new ParameterInterval(-.6, .9)),
        };
        ParameterInterval? requested = name == "exact-ellipse" ? new(0, Math.PI / 2) : null;
        var result = source.CreateExactSubdivision(Options, requested);

        await Assert.That(result.AnalyticGeometry).IsSameReferenceAs(source);
        await Assert.That(result.SourceInterval).IsEqualTo(requested ?? new(source.DomainStart, source.DomainEnd));
        await Assert.That(result.Spans.Count).IsEqualTo((int)row[0]);
        var range = result.ParameterInterval;
        await Assert.That(range.Min).IsEqualTo(row[1]).Within(1e-12);
        await Assert.That(range.Max).IsEqualTo(row[2]).Within(1e-12);
        await AnalyticCurveReference.CheckPoint(result.Tree.Root!.Bounds.Min, row, 3);
        await AnalyticCurveReference.CheckPoint(result.Tree.Root.Bounds.Max, row, 6);
        for (var i = 0; i <= 8; i++)
        {
            var t = range.Evaluate(i / 8d);
            await AnalyticCurveReference.CheckPoint(result.ParameterCurve.Evaluate(t), row, 9 + 3 * i);
        }
        foreach (var leaf in result.Spans)
        {
            var t = leaf.Interval.Evaluate(.25);
            var expected = result.ParameterCurve.Evaluate(t);
            await Assert.That(leaf.Bezier!.Degree).IsEqualTo(2);
            await Assert.That(leaf.Bezier.Evaluate(t).OffsetFrom(expected).Length).IsLessThan(1e-11);
            await Assert.That(result.Tree.Root.Bounds.Contains(expected, 1e-12)).IsTrue();
        }
    }

    /// <summary>Preserves line coordinates on a selected source interval outside the unit interval.</summary>
    [Test]
    public async Task Should_preserve_the_selected_line_parameters()
    {
        var line = new Line3d(new(-10, 4, 0), new(3, 2, 1));
        var range = new ParameterInterval(3, 6);
        var tree = line.CreateExactSubdivision(Options, range);
        await Assert.That(tree.ParameterInterval).IsEqualTo(range);
        foreach (var t in new[] { 3, 4, 6 })
            await Assert.That(tree.ParameterCurve.Evaluate(t).OffsetFrom(line.Evaluate(t)).Length).IsLessThan(1e-12);
    }
}
