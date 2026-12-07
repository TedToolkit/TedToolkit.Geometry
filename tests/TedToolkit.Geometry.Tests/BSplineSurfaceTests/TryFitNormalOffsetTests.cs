namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class TryFitNormalOffsetTests
{
    private const double Tolerance = 1e-7;
    private static readonly Point2d[] ReferenceSites = [new(0, 0), new(.17, .31), new(.5, .5), new(.83, .73), new(1, 1)];

    /// <summary>Compares signed offsets of a polynomial extrusion in the authored UV domain.</summary>
    [Test]
    [Arguments("parabola-out", 2d)]
    [Arguments("parabola-in", -11d)]
    public async Task Should_fit_a_polynomial_parabola(string key, double distance)
    {
        var surface = Parabola([new(-10, 0), new(0, 10), new(10, 0)], [0, 0, 0, 1, 1, 1]);
        await Match(surface, key, distance);
    }

    /// <summary>Compares approximation on an exact rational quarter cylinder on both sides of its wall.</summary>
    [Test]
    [Arguments("cylinder-out", 1d)]
    [Arguments("cylinder-in", -3d)]
    public async Task Should_fit_a_rational_cylinder(string key, double distance)
    {
        var weight = Math.Sqrt(.5);
        var surface = TryFindOffsetSingularityTests.Extrusion([new(10, 0), new(10, 10), new(0, 10)],
            [0, 0, 0, 1, 1, 1], [1, 1, weight, weight, 1, 1]);
        await Match(surface, key, distance);
    }

    /// <summary>Retains the base span partition and permits a geometrically smooth C0 knot.</summary>
    [Test]
    public async Task Should_preserve_spline_breaks_and_check_tangent_continuity()
    {
        var two = Parabola([new(-10, 0), new(-5, 5), new(5, 5), new(10, 0)], [0, 0, 0, .5, 1, 1, 1]);
        var smooth = Parabola([new(-10, 0), new(-5, 5), new(0, 5), new(5, 5), new(10, 0)],
            [0, 0, 0, .5, .5, 1, 1, 1]);
        var twice = await Match(two, "two-spans", 5);
        var joined = await Match(smooth, "smooth-c0-join", 2);
        await Assert.That(SplineBasis.ReadKnotMultiplicity(twice.KnotsU, .5)).IsEqualTo(3);
        await Assert.That(SplineBasis.ReadKnotMultiplicity(joined.KnotsU, .5)).IsEqualTo(3);
    }

    /// <summary>Refuses a true crease where the one-sided normal offsets separate.</summary>
    [Test]
    public async Task Should_refuse_a_geometric_crease()
    {
        var kink = Parabola([new(-10, 0), new(-5, 5), new(0, 5), new(5, 0), new(10, 0)],
            [0, 0, 0, .5, .5, 1, 1, 1]);
        var native = (await ReadReference())["kink-refusal"][0];
        var success = kink.TryFitNormalOffset(2, Tolerance, out var fit, out _);
        await Assert.That(success ? 0d : 1d).IsEqualTo(native);
        await Assert.That(fit).IsNull();
    }

    /// <summary>Verifies argument validation and cancellation before interpolation begins.</summary>
    [Test]
    public async Task Should_refuse_invalid_scales_and_cancel_before_fitting()
    {
        var source = Parabola([new(-10, 0), new(0, 10), new(10, 0)], [0, 0, 0, 1, 1, 1]);
        await Assert.That(() => source.TryFitNormalOffset(0, Tolerance, out _, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.TryFitNormalOffset(1, 0, out _, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.TryFitNormalOffset(1, Tolerance, out _, out _, new(true))).Throws<OperationCanceledException>();
    }

    private static async Task<BSplineSurface> Match(BSplineSurface source, string key, double distance)
    {
        var native = (await ReadReference())[key];
        await Assert.That(source.TryFitNormalOffset(distance, Tolerance, out var approximation, out var bound)).IsTrue().Because(key);
        var fit = approximation!;
        await Assert.That(fit.DegreeU).IsEqualTo((int)native[1]);
        await Assert.That(fit.DegreeV).IsEqualTo((int)native[2]);
        await Assert.That(fit.ActiveSurfaceBounds).IsEqualTo(source.ActiveSurfaceBounds);
        await Assert.That(bound).IsLessThanOrEqualTo(Tolerance);
        for (var i = 0; i < ReferenceSites.Length; i++)
        {
            var uv = ReferenceSites[i];
            var expected = new Point3d(native[3 + i * 3], native[4 + i * 3], native[5 + i * 3]);
            var actual = fit.Evaluate(uv.X, uv.Y);
            await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(bound + native[0] + 5e-12);
        }

        var offset = new OffsetSurface3d(source, distance);
        for (var i = 0; i <= 23; i++)
        for (var j = 0; j <= 7; j++)
        {
            var u = i / 23d;
            var v = j / 7d;
            var gap = fit.Evaluate(u, v).OffsetFrom(offset.Evaluate(u, v)).Length;
            await Assert.That(gap).IsLessThanOrEqualTo(bound + 5e-12).Because($"{key} at ({u},{v})");
        }
        return fit;
    }

    private static BSplineSurface Parabola(Point2d[] controls, double[] knots) =>
        TryFindOffsetSingularityTests.Extrusion(controls, knots);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("certified_offset_fit", "TEDTOOLKIT_CERTIFIED_OFFSET_FIT_REFERENCE");
}
