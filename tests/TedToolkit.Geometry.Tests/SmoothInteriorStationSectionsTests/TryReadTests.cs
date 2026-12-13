using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests.SmoothInteriorStationSectionsTests;

internal sealed class TryReadTests
{
    /// <summary>Compares the bounded mixed partials and their jump with two independently differentiable rational sections.</summary>
    [Test]
    public async Task Should_recover_sided_cartesian_jumps_from_station_taylor_controls()
    {
        var pair = new SmoothInteriorStationSections(default, BuildControls(1), default, BuildControls(2));
        await Assert.That(pair.TryRead(-.1, out _, out _, out _)).IsFalse();
        await Assert.That(pair.TryRead(double.NaN, out _, out _, out _)).IsFalse();
        foreach (var height in new[] { 0d, .125, .5, .875, 1d })
        {
            await Assert.That(pair.TryRead(height, out var before, out var after, out var jump)).IsTrue();
            SmoothInteriorSectionRow[] a = [before.Section, before.StationFirst, before.StationSecond];
            SmoothInteriorSectionRow[] b = [after.Section, after.StationFirst, after.StationSecond];
            SmoothInteriorSectionRow[] differences = [after.Section - before.Section, jump.First, jump.Second];
            var all = true;
            for (var ds = 0; ds <= 2; ds++)
            for (var dt = 0; dt <= 2; dt++)
            {
                var left = Expected(ds, dt, height, 1);
                var right = Expected(ds, dt, height, 2);
                all &= Fits(RowEntry(a[ds], dt), left) && Fits(RowEntry(b[ds], dt), right) &&
                    Fits(RowEntry(differences[ds], dt), right.Subtract(left));
            }
            await Assert.That(all).IsTrue();
        }
    }

    private static ImmutableArray<HomogeneousTaylorControl> BuildControls(double scale)
    {
        // At station displacement s=0, use Bernstein controls in t for the Taylor coefficients of
        // the numerator (1, st, s²+t²) and the denominator (2+scale*s+t).
        const int degree = 4;
        var result = ImmutableArray.CreateBuilder<HomogeneousTaylorControl>(degree + 1);
        for (var i = 0; i <= degree; i++)
        {
            var linear = (double)i / degree;
            var quadratic = (double)(i * (i - 1)) / (degree * (degree - 1));
            IntervalTaylor x = (RoundedInterval)1, y = default, z = RoundedInterval.Outward(quadratic, quadratic);
            IntervalTaylor weight = (RoundedInterval)(2 + linear);
            y[1] = linear;
            z[2] = 1;
            weight[1] = scale;
            result.Add(new(new(x, y, z), weight));
        }
        return result.MoveToImmutable();
    }

    private static Vector3d Expected(int ds, int dt, double t, double scale)
    {
        var denominator = 2 + t;
        var x = Inverse(ds, dt);
        var y = ds * (t * Inverse(ds - 1, dt) + dt * Inverse(ds - 1, dt - 1));
        var z = t * t * x + 2 * dt * t * Inverse(ds, dt - 1) + dt * (dt - 1) * Inverse(ds, dt - 2) +
            ds * (ds - 1) * Inverse(ds - 2, dt);
        return new(x, y, z);

        double Inverse(int s, int h)
        {
            if (s < 0 || h < 0)
                return 0;
            var order = s + h;
            ReadOnlySpan<double> signedFactorials = [1, -1, 2, -6, 24];
            return signedFactorials[order] * Math.Pow(scale, s) / Math.Pow(denominator, order + 1);
        }
    }

    private static RoundedVector3d RowEntry(SmoothInteriorSectionRow row, int order) => order switch
    {
        0 => row.Value,
        1 => row.HeightDerivative,
        _ => row.HeightSecondDerivative,
    };

    private static bool Fits(RoundedVector3d enclosure, Vector3d point) => FitsCoordinate(enclosure.X, point.X) &&
        FitsCoordinate(enclosure.Y, point.Y) && FitsCoordinate(enclosure.Z, point.Z);

    private static bool FitsCoordinate(RoundedInterval interval, double value) => interval.High - interval.Low < 1e-11 &&
        interval.Low - 2e-13 <= value && value <= interval.High + 2e-13;
}
