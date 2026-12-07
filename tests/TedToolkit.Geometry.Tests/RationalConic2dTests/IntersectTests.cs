namespace TedToolkit.Geometry.Tests.RationalConic2dTests;

internal sealed class IntersectTests
{
    /// <summary>Checks isolated intersections on both original parameter charts after applying planar placement.</summary>
    [Test]
    [Arguments("ellipse-pair")]
    [Arguments("placed-pair")]
    [Arguments("hyperbola-line")]
    public async Task Should_match_native_paired_parameters_and_spatial_points(string key)
    {
        RationalConic2d first = key == "hyperbola-line" ? new(RationalConicKind.Hyperbola, 2, 1) :
            new RationalConic2d(RationalConicKind.Ellipse, 2, 1);
        RationalConic2d second = key == "hyperbola-line" ? new(RationalConicKind.Line, .5) :
            new RationalConic2d(RationalConicKind.Ellipse, 1, 2);
        if (key == "placed-pair")
        {
            first = first.Transform(.4, new(.5, -.7));
            second = second.Transform(-.36, new(.7, -.2));
        }
        var hits = first.Intersect(second).OrderBy(hit => hit.Parameter).ToArray();
        var native = (await EvaluateTests.ReadReference())[key].Chunk(5).OrderBy(hit => hit[0]).ToArray();
        await Assert.That(hits.Length).IsEqualTo(native.Length);
        for (var i = 0; i < hits.Length; i++)
        {
            var hit = hits[i];
            var expected = native[i];
            await Assert.That(hit.Parameter).IsEqualTo(expected[0]).Within(2e-9);
            await Assert.That(hit.OtherParameter).IsEqualTo(expected[1]).Within(2e-9);
            var point = first.Evaluate(hit.Parameter);
            await Assert.That(point.DistanceTo(new(expected[3], expected[4]))).IsLessThan(1e-8);
            await Assert.That(point.DistanceTo(second.Evaluate(hit.OtherParameter))).IsLessThan(1e-8);
        }
    }

    /// <summary>Checks a parabolic intersection in both operand orders and verifies the local substitution independently.</summary>
    [Test]
    public async Task Should_substitute_parabolic_coefficients_in_ascending_power_order()
    {
        var line = new RationalConic2d(RationalConicKind.Line, 4);
        var parabola = new RationalConic2d(RationalConicKind.Parabola, 1);
        var reference = await EvaluateTests.ReadReference();
        var native = reference["line-parabola"];
        var root = parabola.IntersectLocalEquation(line.GetImplicitEquation()).Single();
        var hit = parabola.Intersect(line).Single();
        await Assert.That(root).IsEqualTo(native[1]).Within(2e-13);
        await Assert.That(hit.Parameter).IsEqualTo(native[1]).Within(2e-13);
        await Assert.That(hit.OtherParameter).IsEqualTo(native[0]).Within(2e-13);
        await Assert.That(parabola.Evaluate(hit.Parameter)).IsEqualTo(new Point2d(4, 4));
        var historical = reference["parabola-native-polynomial"];
        await Assert.That(historical.Any(value => Math.Abs(value - .5) < 2e-13)).IsTrue();
    }

    /// <summary>Checks a zero-ordinate line and excludes an overlapping or disjoint conic from isolated results.</summary>
    [Test]
    public async Task Should_report_only_isolated_crossings_for_axes_and_coincident_conics()
    {
        var line = new RationalConic2d(RationalConicKind.Line, 0);
        var ellipse = new RationalConic2d(RationalConicKind.Ellipse, 2, 1);
        var crossings = ellipse.Intersect(line);
        await Assert.That(crossings.Select(hit => hit.Parameter).Order().SequenceEqual(new[] { 0d, 2d })).IsTrue();
        await Assert.That(ellipse.Intersect(ellipse).Length).IsEqualTo(0);
        await Assert.That(ellipse.Intersect(ellipse.Transform(0, new(5, 0))).Length).IsEqualTo(0);
    }
}
