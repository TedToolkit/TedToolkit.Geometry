using static TedToolkit.Geometry.Tests.SmlibReference;

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class EvaluateWithDerivativesTests
{
    /// <summary>Uses the input U and V parameter widths for the partials of a bilinear saddle.</summary>
    [Test]
    public async Task Should_evaluate_a_bilinear_saddle_on_shifted_domains()
    {
        var surface = new BSplineSurface(
            1, 1, [new(0, 0, 0), new(0, 8, 0), new(4, 0, 0), new(4, 8, 12)], [-2, -2, 2, 2], [10, 10, 14, 14]);

        var (point, du, dv) = surface.EvaluateWithDerivatives(0, 12);

        await Assert.That(point).IsEqualTo(new Point3d(2, 4, 3));
        await Assert.That(du).IsEqualTo(new Vector3d(1, 0, 1.5));
        await Assert.That(dv).IsEqualTo(new Vector3d(0, 2, 1.5));
    }

    /// <summary>Differentiates an analytic rational bilinear patch whose weights vary along both axes.</summary>
    [Test]
    public async Task Should_apply_the_quotient_rule_in_both_directions()
    {
        var surface = new BSplineSurface(
            1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 1)], [0, 0, 1, 1], [0, 0, 1, 1],
            [1, 2, 3, 8]);

        var (point, du, dv) = surface.EvaluateWithDerivatives(0.5, 0.5);

        await AssertTriplet(new Vector3d(point.X, point.Y, point.Z), [11.0 / 14, 10.0 / 14, 8.0 / 14], "rational point");
        await AssertTriplet(du, [33.0 / 49, 2.0 / 49, 24.0 / 49], "rational dU");
        await AssertTriplet(dv, [2.0 / 49, 40.0 / 49, 32.0 / 49], "rational dV");
    }

    /// <summary>Uses the right U span at an interior crease while the V derivative remains continuous.</summary>
    [Test]
    public async Task Should_evaluate_the_right_partial_at_a_repeated_knot()
    {
        var surface = new BSplineSurface(
            2, 1,
            [
                new(0, 0, 0), new(0, 0, 1), new(1, 0, 0), new(1, 0, 1), new(2, 0, 0), new(2, 0, 1),
                new(2, 1.5, 0), new(2, 1.5, 1), new(2, 3, 0), new(2, 3, 1),
            ],
            [0, 0, 0, 0.5, 0.5, 1, 1, 1], [0, 0, 1, 1]);

        var (point, du, dv) = surface.EvaluateWithDerivatives(0.5, 0.25);

        await Assert.That(point).IsEqualTo(new Point3d(2, 0, 0.25));
        await Assert.That(du).IsEqualTo(new Vector3d(0, 6, 0));
        await Assert.That(dv).IsEqualTo(new Vector3d(0, 0, 1));
    }

    /// <summary>Compares surface points and both partials with the pinned C++ SMLib results.</summary>
    [Test]
    public async Task Should_match_the_pinned_smlib_surface_corpus()
    {
        var (fixtures, samples) = await LoadAsync<SurfaceFixture, SmlibSample>(
            "surfaces", "TEDTOOLKIT_GEOMETRY_SMLIB_SURFACE_REFERENCE");
        var surfaces = fixtures.ToDictionary(fixture => fixture.Id, fixture => fixture.CreateSurface());
        var counts = samples.CountBy(sample => sample.SurfaceId).ToDictionary();

        await Assert.That(counts.Count).IsEqualTo(surfaces.Count);
        await Assert.That(samples.Select(sample => (sample.SurfaceId, sample.U, sample.V)).Distinct().Count())
            .IsEqualTo(samples.Length);
        foreach (var fixture in fixtures)
        {
            var surface = surfaces[fixture.Id];
            await Assert.That(surface.DomainU).IsEqualTo((fixture.KnotsU[0], fixture.KnotsU[^1]));
            await Assert.That(surface.DomainV).IsEqualTo((fixture.KnotsV[0], fixture.KnotsV[^1]));
            await Assert.That(counts[fixture.Id]).IsEqualTo(
                (8 * (fixture.KnotsU.Length - 1) + 1) * (8 * (fixture.KnotsV.Length - 1) + 1));
        }

        var maxPointError = 0.0;
        var maxDuError = 0.0;
        var maxDvError = 0.0;
        foreach (var sample in samples)
        {
            var surface = surfaces[sample.SurfaceId];
            var (point, du, dv) = surface.EvaluateWithDerivatives(sample.U, sample.V);
            var location = FormattableString.Invariant($"{sample.SurfaceId} at ({sample.U:R}, {sample.V:R})");
            await Assert.That(surface.Evaluate(sample.U, sample.V)).IsEqualTo(point).Because(location);
            maxPointError = Math.Max(maxPointError,
                await AssertTriplet(new Vector3d(point.X, point.Y, point.Z), sample.Point, $"{location} point"));
            maxDuError = Math.Max(maxDuError, await AssertTriplet(du, sample.DerivativeU, $"{location} dU"));
            maxDvError = Math.Max(maxDvError, await AssertTriplet(dv, sample.DerivativeV, $"{location} dV"));
        }

        Console.WriteLine(FormattableString.Invariant(
            $"Compared {samples.Length} samples from {surfaces.Count} surfaces. Maximum absolute component errors: point {maxPointError:E3}, dU {maxDuError:E3}, dV {maxDvError:E3}."));
    }

    private static async Task<double> AssertTriplet(Vector3d actual, double[] expected, string location)
    {
        var x = await AssertClose(actual.X, expected[0], $"{location} X");
        var y = await AssertClose(actual.Y, expected[1], $"{location} Y");
        var z = await AssertClose(actual.Z, expected[2], $"{location} Z");
        return Math.Max(x, Math.Max(y, z));
    }

    private sealed record SurfaceFixture(
        string Id, int DegreeU, int DegreeV, double[][] ControlPoints, double[] KnotsU, double[] KnotsV,
        int[] MultiplicitiesU, int[] MultiplicitiesV, double[]? Weights)
    {
        public BSplineSurface CreateSurface() => new(
            DegreeU, DegreeV, Array.ConvertAll(ControlPoints, point => new Point3d(point[0], point[1], point[2])),
            Expand(KnotsU, MultiplicitiesU), Expand(KnotsV, MultiplicitiesV), Weights);

        private static double[] Expand(double[] knots, int[] multiplicities) =>
            knots.SelectMany((knot, index) => Enumerable.Repeat(knot, multiplicities[index])).ToArray();
    }

    private sealed record SmlibSample(
        string SurfaceId, double U, double V, double[] Point, double[] DerivativeU, double[] DerivativeV);
}
