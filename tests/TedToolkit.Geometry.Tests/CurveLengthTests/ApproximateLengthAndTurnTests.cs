namespace TedToolkit.Geometry.Tests;

internal sealed class ApproximateLengthAndTurnTests
{
    /// <summary>Compares chord lengths and oriented endpoint turns against the pinned planar evaluator.</summary>
    [Test]
    [Arguments("left", 1d, 0d, 1d, 5)]
    [Arguments("right", -1d, 0d, 1d, 5)]
    [Arguments("trimmed", 1d, .25, .75, 7)]
    public async Task Should_match_native_quadratic_turn(string name, double sign, double from, double to, int samples)
    {
        var curve = new BSplineCurve2d(2, [default, new(2, 0), new(2, sign * 2)], [0, 0, 0, 1, 1, 1]);
        await Compare(name, curve, samples, new(from, to));
    }

    /// <summary>Uses the chosen knot side and keeps net turns beyond a single revolution.</summary>
    [Test]
    public async Task Should_match_knot_side_and_multi_turn_length()
    {
        var winding = new BSplineCurve2d(1, [default, new(1, 0), new(1, 1), new(0, 1), default,
            new(1, 0), new(1, 1), new(0, 1), default], [0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 8]);
        var result = await Compare("winding", winding, 8);
        await Assert.That(result.TurnRadians > Math.Tau).IsTrue();
        var corner = new BSplineCurve2d(1, [default, new(1, 0), new(1, 1)], [0, 0, .5, 1, 1]);
        await Compare("knot-end", corner, 5, new(0, .5));
    }

    /// <summary>Preserves the native turn policy for a stationary end and exact line length.</summary>
    [Test]
    public async Task Should_handle_a_stationary_tangent_and_a_line()
    {
        var cusp = new BSplineCurve2d(3, [default, default, new(1, 2), new(2, 2)], [0, 0, 0, 0, 1, 1, 1, 1]);
        await Compare("stationary", cusp, 5);
        await Compare("line", new Line2d(default, new(2, 1)), 5, new(0, 1));
    }

    /// <summary>Accepts a single finite parameter and rejects an unbounded default or invalid sample count.</summary>
    [Test]
    public async Task Should_validate_the_sampling_interval_and_count()
    {
        var line = new Line2d(default, new(2, 1));
        var point = line.ApproximateLengthAndTurn(interval: new(.25));
        await Assert.That(point).IsEqualTo((0d, 0d));
        Action unbounded = () => line.ApproximateLengthAndTurn();
        Action noChords = () => line.ApproximateLengthAndTurn(0, new(0, 1));
        await Assert.That(unbounded).Throws<ArgumentOutOfRangeException>();
        await Assert.That(noChords).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task<(double Length, double TurnRadians)> Compare(string name, ICurve2d curve, int samples,
        ParameterInterval? interval = null)
    {
        var actual = curve.ApproximateLengthAndTurn(samples, interval);
        var native = (await CurvatureSampleReference.Read())[$"planar-length-{name}"];
        await Assert.That(actual.Length).IsEqualTo(native[0]).Within(2e-14);
        await Assert.That(actual.TurnRadians).IsEqualTo(native[1]).Within(2e-14);
        return actual;
    }
}
