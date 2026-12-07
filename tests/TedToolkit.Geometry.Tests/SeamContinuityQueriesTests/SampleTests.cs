namespace TedToolkit.Geometry.Tests;

internal sealed class SampleTests
{
    /// <summary>Checks reverse sampling over a subrange while keeping each fraction in full-edge coordinates.</summary>
    [Test]
    public async Task Should_match_a_reversed_interval_part()
    {
        var stations = SeamContinuityQueries.Sample(SeamContinuityReference.Line, new(.1, .9),
            (SeamContinuityReference.PlaneFace(), false), (SeamContinuityReference.GraphFace(), false), 4, .85, .15);
        await SeamContinuityReference.CheckStations("reversed-part", stations);
        await Assert.That(stations[0].Fraction).IsGreaterThan(stations[^1].Fraction);
    }

    /// <summary>Checks that a zero tangent is skipped without renumbering the other edge fractions.</summary>
    [Test]
    public async Task Should_skip_the_cusp_station()
    {
        var cusp = new BSplineCurve(3, [default, new(0, 1, 0), default, new(0, 1, 0)], [0, 0, 0, 0, 1, 1, 1, 1]);
        var stations = SeamContinuityQueries.Sample(cusp, new(0, 1),
            (SeamContinuityReference.PlaneFace(), false), (SeamContinuityReference.GraphFace(), false), 5);
        var expected = (await CurvatureSampleReference.Read())["seam-cusp-stations"];
        await Assert.That(stations.Length).IsEqualTo((int)expected[0]);
        await Assert.That(stations.Select(station => station.Fraction).SequenceEqual(expected[1..])).IsTrue();
    }

    /// <summary>Checks rejection of nonfinite station parameters and subrange bounds.</summary>
    [Test]
    public async Task Should_reject_nonfinite_inputs()
    {
        var flags = (await CurvatureSampleReference.Read())["seam-invalid"];
        await Assert.That(flags.All(flag => flag == 1)).IsTrue();
        var a = (SeamContinuityReference.PlaneFace(), false);
        var b = (SeamContinuityReference.GraphFace(), false);
        Action parameter = () => SeamContinuityQueries.Measure(SeamContinuityReference.Line, double.NaN, a, b);
        Action fraction = () => SeamContinuityQueries.Sample(SeamContinuityReference.Line, new(.1, .9), a, b, 4, 0, double.PositiveInfinity);
        await Assert.That(parameter).Throws<ArgumentOutOfRangeException>();
        await Assert.That(fraction).Throws<ArgumentOutOfRangeException>();
    }
}
