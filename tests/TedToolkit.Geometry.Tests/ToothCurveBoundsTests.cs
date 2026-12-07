using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry.Tests;

internal sealed class ToothCurveBoundsTests
{
    private static readonly RoundedVector3d Held = new(new(1, 2), new(-1, 1), default);

    [Test]
    public async Task Should_match_native_point_series_angle_intervals_and_fallbacks()
    {
        var native = await ReadNative();
        await SplineSpaceTests.Match(Ends(ToothCurveBounds.Pi), native["pi"], "pi");
        await Assert.That(ToothCurveBounds.Pi).IsEqualTo(new Interval(Math.PI, Math.BitIncrement(Math.PI)));
        double[] angles = [0, -0.0, 1e-300, -.000037, .5, -1, Math.PI, 10_000, -1_048_576];
        for (var i = 0; i < angles.Length; i++)
        {
            var angle = angles[i];
            var (sine, cosine) = ToothCurveBounds.GetSinCos(angle);
            var atan = ToothCurveBounds.GetAtan(angle);
            double[] values = [sine.Low, sine.High, cosine.Low, cosine.High, atan.Low, atan.High];
            var angularTolerance = Math.Max(1e-12, 2e-15 * Math.Abs(angle));
            for (var end = 0; end < values.Length; end++)
                await Assert.That(values[end]).IsEqualTo(native["point-series"][6 * i + end])
                    .Within(end < 4 ? angularTolerance : 1e-13).Because($"angle {angle}, endpoint {end}");
            await Assert.That(Holds(sine, Math.Sin(angle)) && Holds(cosine, Math.Cos(angle))).IsTrue().Because($"angle {angle}");
            await Assert.That(sine.High - sine.Low < angularTolerance && cosine.High - cosine.Low < angularTolerance).IsTrue().Because($"angle {angle}");
            await Assert.That(Holds(atan, Math.Atan(angle))).IsTrue().Because($"angle {angle}");
        }
        double[] unsupported = [double.NaN, double.PositiveInfinity, 1e300];
        await SplineSpaceTests.Match([.. unsupported.SelectMany(angle => Pair(ToothCurveBounds.GetSinCos(angle)))],
            native["wide-angles"], "point fallbacks");
        Interval[] ranges = [new(-3, -2.7), new(0, .25), new(99_999.75, 100_000.25), new(-1, 9), Interval.Whole];
        await SplineSpaceTests.Match([.. ranges.SelectMany(range => Pair(ToothCurveBounds.GetSinCos(range)))],
            native["angle-intervals"], "angle interval series");
    }

    [Test]
    public async Task Should_hold_dense_trigonometric_values_across_quadrants()
    {
        var random = new Random(0xB0D);
        for (var interval = 0; interval < 2_000; interval++)
        {
            var middle = -1e4 + 2e4 * random.NextDouble();
            var radius = 0.5 * Math.Pow(10, -12 + 12.3 * random.NextDouble());
            var lo = middle - radius;
            var hi = middle + radius;
            var (sine, cosine) = ToothCurveBounds.GetSinCos(new Interval(lo, hi));
            for (var sample = 0; sample < 100; sample++)
            {
                var angle = Math.Clamp(lo + (hi - lo) * sample / 99, lo, hi);
                var (s, c) = Math.SinCos(angle);
                var enclosed = Holds(sine, s) && Holds(cosine, c);
                if (!enclosed)
                    await Assert.That(enclosed).IsTrue().Because($"angle {angle} in [{lo}, {hi}]");
            }
        }
    }

    [Test]
    public async Task Should_match_native_arctangent_and_enclose_unbounded_rays()
    {
        Interval[] inputs = [new(-1e6, -3), new(-.5, .25), new(2, 1e300), new(double.NegativeInfinity, 0), new(0, double.PositiveInfinity)];
        await SplineSpaceTests.Match([.. inputs.SelectMany(value => Ends(ToothCurveBounds.GetAtan(value)))],
            (await ReadNative())["atan-intervals"], "arctangent ranges");
        for (var i = 0; i < 3; i++)
        {
            var input = inputs[i];
            var range = ToothCurveBounds.GetAtan(input);
            for (var j = 0; j <= 50; j++)
                await Assert.That(Holds(range, Math.Atan(double.Lerp(input.Low, input.High, j / 50d)))).IsTrue();
        }
        await Assert.That(ToothCurveBounds.GetAtan(inputs[3]).Low).IsLessThan(-Math.PI / 2);
        await Assert.That(ToothCurveBounds.GetAtan(inputs[4]).High).IsGreaterThan(Math.PI / 2);
        var quarter = ToothCurveBounds.GetAtan(1d);
        await Assert.That(quarter.Low <= Math.BitIncrement(Math.PI) / 4 && quarter.High >= Math.PI / 4).IsTrue();
    }

    [Test]
    public async Task Should_match_native_box_distance_square_and_rotation_enclosures()
    {
        var native = await ReadNative();
        Interval[] inputs = [new(-1, 2), new(0, 0), new(2, 3), new(-4, -2), new(0, 1e-200)];
        await SplineSpaceTests.Match([.. inputs.SelectMany(value => Ends(ToothCurveBounds.Square(value)))], native["squares"], "squares");
        foreach (var value in inputs)
        {
            var square = ToothCurveBounds.Square(value);
            await Assert.That(square.Low).IsGreaterThanOrEqualTo(0);
            for (var j = 0; j <= 10; j++)
            {
                var sample = double.Lerp(value.Low, value.High, j / 10d);
                await Assert.That(square.Low <= sample * sample && sample * sample <= square.High).IsTrue();
            }
        }
        var (middle, radius) = ToothCurveBounds.GetHalfWidth(-2.5, .75);
        var off = ToothCurveBounds.GetDistanceUpperBound(default, Held);
        var apart = ToothCurveBounds.GetDistanceUpperBound(new(3, 0), new Point2d(0, 4));
        await SplineSpaceTests.Match([middle, radius, ToothCurveBounds.GetMaximumMagnitude(Held), off, apart], native["box-and-distance"], "distance");
        await Assert.That(off).IsGreaterThanOrEqualTo(Math.Sqrt(5));
        await Assert.That(apart).IsGreaterThanOrEqualTo(5);
        var rotated = ToothCurveBounds.Rotate(new(.125, .375), Held);
        await SplineSpaceTests.Match([.. Ends(rotated.X), .. Ends(rotated.Y)], native["rotate"], "rotation");
        foreach (var angle in new[] { .125, .25, .375 })
        foreach (var point in new[] { new Point2d(1, -1), new(1, 1), new(2, -1), new(2, 1) })
        {
            var (sine, cosine) = Math.SinCos(angle);
            await Assert.That(Holds(rotated.X, cosine * point.X - sine * point.Y) &&
                Holds(rotated.Y, sine * point.X + cosine * point.Y)).IsTrue();
        }
    }

    [Test]
    public async Task Should_match_native_taylor_bounds_and_cover_the_quadratic_in_both_directions()
    {
        var centered = ToothCurveBounds.GetTaylorAround(1, -2, 2, .5);
        var forward = ToothCurveBounds.GetTaylorFromEnd(1, -2, 2, .5, true);
        var backward = ToothCurveBounds.GetTaylorFromEnd(1, -2, 2, .5, false);
        await SplineSpaceTests.Match([.. Ends(centered), .. Ends(forward), .. Ends(backward)], (await ReadNative())["taylor"], "Taylor");
        for (var i = -32; i <= 32; i++)
        {
            var t = i / 64d;
            var value = 1 - 2 * t + t * t;
            await Assert.That(centered.Low <= value && value <= centered.High).IsTrue();
            var directed = i >= 0 ? forward : backward;
            await Assert.That(directed.Low <= value && value <= directed.High).IsTrue();
        }
    }

    [Test]
    public async Task Should_match_native_chord_bounds_and_cover_the_sagitta_in_either_orientation()
    {
        var values = (await ReadNative())["circular-chords"];
        const int rowLength = 19;
        for (var i = 0; i < values.Length; i += rowLength)
        {
            var radius = values[i];
            var width = values[i + 3];
            var error = values[i + 4];
            Point2d a = new(values[i + 5], values[i + 6]), b = new(values[i + 7], values[i + 8]);
            var bend = new ToothDerivativeBounds(ReadVector(values, i + 9), ReadVector(values, i + 13), radius);
            var forward = ToothCurveBounds.GetChordError(width, a, b, error, bend);
            var backward = ToothCurveBounds.GetChordError(width, b, a, error, bend);
            var nativeForward = values[i + 17];
            await Assert.That(forward).IsEqualTo(nativeForward).Within(5e-12 * nativeForward + 5e-20);
            await Assert.That(backward).IsEqualTo(values[i + 18]).Within(5e-12 * nativeForward + 5e-20);
            var sine = Math.Sin(.25 * (values[i + 2] - values[i + 1]));
            var sagitta = 2 * radius * sine * sine;
            var byMagnitude = width * width * radius / 8 + error;
            await Assert.That(forward >= sagitta && forward <= byMagnitude * (1 + 1e-12)).IsTrue();
            await Assert.That(forward).IsLessThanOrEqualTo(2 * (sagitta + error));
        }
    }

    [Test]
    public async Task Should_use_the_across_chord_bound_only_when_it_can_prove_progress()
    {
        var native = await ReadNative();
        Point2d a = new(1, .5), b = new(4, 2);
        var bend = new ToothDerivativeBounds(new(new(2, 4), new(1, 2), default), new(2, 1, default), Math.BitIncrement(Math.Sqrt(5)));
        var stalled = bend with { First = new(new(-1, 2), new(-1, 2), default) };
        var across = ToothCurveBounds.GetChordError(1, a, b, 0, bend);
        var noProgress = ToothCurveBounds.GetChordError(1, a, b, 0, stalled);
        await SplineSpaceTests.Match([across, ToothCurveBounds.GetChordError(1, b, a, 0, bend), noProgress,
            ToothCurveBounds.GetChordError(1, a, a, 0, bend), ToothCurveBounds.GetChordError(1, a, b, 2, bend)],
            native["chord-choices"], "chord choices");
        await Assert.That(across).IsLessThan(1e-12);
        await Assert.That(noProgress).IsGreaterThanOrEqualTo(Math.Sqrt(5) / 8);

        await SplineSpaceTests.Match([
            Flag(ToothCurveBounds.Exact(double.PositiveInfinity) == Interval.Whole),
            Flag(ToothCurveBounds.Square(new(double.NaN, 1)) == Interval.Whole),
            Flag(ToothCurveBounds.GetAtan(double.NaN) == Interval.Whole),
            Flag(ToothCurveBounds.GetAtan(new Interval(0, double.NaN)) == Interval.Whole),
            Flag(double.IsPositiveInfinity(ToothCurveBounds.GetDistanceUpperBound(new Point2d(double.NaN, 0), Held))),
            Flag(double.IsPositiveInfinity(ToothCurveBounds.GetChordError(1, a, b, -1, bend))),
            Flag(double.IsPositiveInfinity(ToothCurveBounds.GetChordError(1, new(double.NaN, 0), b, 0, bend))),
            Flag(double.IsPositiveInfinity(ToothCurveBounds.GetChordError(1, a, b, 0, ToothDerivativeBounds.Unknown))),
        ], native["unknown-bounds"], "unknown bounds");
    }

    private static RoundedVector3d ReadVector(double[] values, int start) =>
        new(new(values[start], values[start + 1]), new(values[start + 2], values[start + 3]), default);

    private static bool Holds(Interval bounds, double computed)
    {
        // Allow the platform reference value three representable steps of evaluation rounding.
        for (var i = 0; i < 3; i++)
            bounds = new(Math.BitDecrement(bounds.Low), Math.BitIncrement(bounds.High));
        return bounds.Low <= computed && computed <= bounds.High;
    }

    private static double Flag(bool value) => value ? 1 : 0;
    private static double[] Ends(Interval value) => [value.Low, value.High];
    private static double[] Pair((Interval Sin, Interval Cos) pair) => [pair.Sin.Low, pair.Sin.High, pair.Cos.Low, pair.Cos.High];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("tooth_curve_bounds", "TEDTOOLKIT_TOOTH_CURVE_BOUNDS_REFERENCE");
}
