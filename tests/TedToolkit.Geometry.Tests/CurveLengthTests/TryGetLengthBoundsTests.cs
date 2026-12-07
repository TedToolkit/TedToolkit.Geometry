namespace TedToolkit.Geometry.Tests;

internal sealed class TryGetLengthBoundsTests
{
    /// <summary>Compares successful enclosures and rounding-floor refusal with SolidCore's certified length routine.</summary>
    [Test]
    [Arguments("line", 1e-9)]
    [Arguments("cubic", 1e-5)]
    [Arguments("rational", 1e-5)]
    [Arguments("floor", 0d)]
    public async Task Should_match_the_native_decision_and_enclose_the_arc_length(string name, double width)
    {
        var domain = new ParameterInterval(0, 1);
        ICurve3d curve;
        double expected;
        switch (name)
        {
            case "cubic":
                var cubic = new BSplineCurve(3, [default, new(0, 1.4, .2), new(2, -.5, .6), new(3, 1, 2)],
                    [0, 0, 0, 0, 1, 1, 1, 1]);
                curve = cubic;
                domain = new(.125, .875);
                expected = cubic.GetArcLength(domain);
                break;
            case "rational":
                curve = new BSplineCurve(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [0, 0, 0, 1, 1, 1],
                    [1, Math.Sqrt(.5), 1]);
                expected = Math.PI / 2;
                break;
            default:
                curve = new LineSegment3d(default, new(2, 1, 2));
                expected = 3;
                break;
        }
        var native = (await CurvatureSampleReference.Read())[$"certified-length-{name}"];

        var success = curve.TryGetLengthBounds(domain, width, out var length);

        await Assert.That(success).IsEqualTo(native[0] == 1);
        if (!success)
        {
            await Assert.That(length).IsEqualTo(default(CurveLengthBounds));
            return;
        }
        await Assert.That(length.Upper - length.Lower).IsLessThanOrEqualTo(width);
        await Assert.That(length.Lower).IsLessThanOrEqualTo(native[2]);
        await Assert.That(length.Upper).IsGreaterThanOrEqualTo(native[1]);
        await Assert.That(length.Lower).IsLessThanOrEqualTo(expected);
        await Assert.That(length.Upper).IsGreaterThanOrEqualTo(expected);
        var margin = native[2] * .01;
        await Assert.That(curve.TryProveLengthAtMost(domain, native[2] + margin, out var below)).IsTrue();
        await Assert.That(below).IsTrue();
        await Assert.That(curve.TryProveLengthAtMost(domain, native[1] - margin, out var above)).IsTrue();
        await Assert.That(above).IsFalse();
    }

    [Test]
    public async Task Should_distinguish_an_unresolved_work_budget_from_a_proved_result()
    {
        var curve = new BSplineCurve(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)],
            [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
        var range = new ParameterInterval(0, 1);
        await Assert.That(curve.TryProveLengthAtMost(range, 1.6, out _, maximumSubdivisions: 0)).IsFalse();
        await Assert.That(curve.TryProveLengthAtMost(range, 1.6, out var shortEnough, maximumSubdivisions: 64)).IsTrue();
        await Assert.That(shortEnough).IsTrue();
        await Assert.That(curve.TryProveLengthAtMost(range, 1.55, out var tooLong, maximumSubdivisions: 64)).IsTrue();
        await Assert.That(tooLong).IsFalse();
        await Assert.That(curve.TryProveLengthAtMost(new(.5), 0, out var empty, maximumSubdivisions: 0)).IsTrue();
        await Assert.That(empty).IsTrue();
    }

    /// <summary>Measures both smooth spans of a discontinuous spline without charging for the positional jump.</summary>
    [Test]
    public async Task Should_sum_the_smooth_spans_and_exclude_the_jump()
    {
        var curve = BSplineCurve.FromControlNet(1, [new(0, 0, 0), new(1, 0, 0), new(100, 0, 0), new(102, 0, 0)],
            [0, 0, .5, .5, 1, 1]);

        var success = curve.TryGetLengthBounds(new(0, 1), 1e-9, out var length);

        await Assert.That(success).IsTrue();
        await Assert.That(length.Lower).IsEqualTo(3).Within(1e-12);
        await Assert.That(length.Upper).IsEqualTo(3).Within(1e-12);
        await Assert.That(curve.TryGetLengthBounds(new(.5), 0, out var empty)).IsTrue();
        await Assert.That(empty).IsEqualTo(default(CurveLengthBounds));
    }
}
