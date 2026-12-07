using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class FreeCurveSamplingTests
{
    private static readonly double Weight = Math.Sqrt(.5);
    private static readonly SplineCurveRecord Arc = new(2, [new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)],
        [0, 0, 0, 1, 1, 1], [1, Weight, 1]);
    private static readonly SplineCurveRecord Line = new(2, [default, new(5, 0, 0), new(10, 0, 0)], [0, 0, 0, 1, 1, 1], []);

    [Test]
    [Arguments("0.1", .1, false)]
    [Arguments("0.01", .01, false)]
    [Arguments("0.001", .001, false)]
    [Arguments("angle", .5, true)]
    public async Task Should_match_the_native_quarter_circle_and_keep_its_chords_within_tolerance(string name, double chord, bool angle)
    {
        var samples = CurveTessellator.Sample(Arc, 0, 1, chord, angle ? Math.PI / 9 : null);
        await CheckNative(samples, $"free-curve-arc-{name}");
        await Assert.That(samples.Points[0]).IsEqualTo(new Point3d(10, 0, 0));
        await Assert.That(samples.Points[^1]).IsEqualTo(new Point3d(0, 10, 0));
        var maximum = samples.Points.Zip(samples.Points.Skip(1), (a, b) => 10 - a.Midpoint(b).OffsetFrom(default).Length).Max();
        await Assert.That(maximum).IsLessThanOrEqualTo(chord * 1.0001);
        if (angle)
        {
            var turn = samples.Points.Zip(samples.Points.Skip(1), (a, b) => a.OffsetFrom(default).AngleTo(b.OffsetFrom(default))).Max();
            await Assert.That(turn).IsLessThanOrEqualTo(Math.PI / 9 + 1e-12);
        }
    }

    [Test]
    public async Task Should_start_with_four_spans_when_the_ends_meet_within_the_requested_tolerance()
    {
        var circle = new SplineCurveRecord(2,
            [new(10, 0, 0), new(10, 10, 0), new(0, 10, 0), new(-10, 10, 0), new(-10, 0, 0), new(-10, -10, 0),
                new(0, -10, 0), new(10, -10, 0), new(10, 0, 0)], [0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4],
            [1, Weight, 1, Weight, 1, Weight, 1, Weight, 1]);
        var closed = CurveTessellator.Sample(circle, 0, 4, 100);
        await CheckNative(closed, "free-curve-circle");
        await Assert.That(closed.Points.Length).IsEqualTo(5);
        var near = CurveTessellator.Sample(Line, 0, .01, .2);
        await CheckNative(near, "free-curve-near-closed");
        await Assert.That(near.Points.Length).IsEqualTo(5);
        await Assert.That(near.Points[0] == near.Points[^1]).IsFalse();
        var line = CurveTessellator.Sample(Line, 0, 1, .01, Math.PI / 9);
        await CheckNative(line, "free-curve-line");
        await Assert.That(line.Points.Length).IsEqualTo(2);
    }

    [Test]
    [Arguments(2, false)]
    [Arguments(2, true)]
    [Arguments(3, false)]
    [Arguments(3, true)]
    [Arguments(5, false)]
    [Arguments(5, true)]
    public async Task Should_match_periodic_control_curves_on_both_sides_of_the_wrap(int degree, bool angle)
    {
        var periodic = BSplineCurve.CreatePeriodicFromControlPoints(
            [new(10, 0, 0), new(5, 8, 1), new(-5, 8, 0), new(-10, 0, -1), new(-5, -8, 0), new(5, -8, 2)], degree);
        var chord = angle ? .05 : .01;
        var samples = CurveTessellator.Sample(CurveConverter.ToRecord(periodic), 0, 1, chord, angle ? Math.PI / 9 : null);
        await CheckNative(samples, $"free-curve-periodic-{degree}-{(angle ? "angle" : "chord")}");
        await Assert.That(samples.Points[0].OffsetFrom(samples.Points[^1]).Length).IsLessThan(1e-12);
        var chords = samples.Points.Zip(samples.Points.Skip(1), (a, b) => new LineSegment3d(a, b)).ToArray();
        var deviation = 0d;
        for (var i = 0; i <= 100; i++)
        {
            var nearStart = periodic.Evaluate(i / 1000d);
            var nearEnd = periodic.Evaluate(1 - i / 1000d);
            deviation = Math.Max(deviation, Math.Max(chords.Min(line => line.ClosestPointTo(nearStart).Distance),
                chords.Min(line => line.ClosestPointTo(nearEnd).Distance)));
        }
        await Assert.That(deviation).IsLessThanOrEqualTo(chord * 1.5);
    }

    [Test]
    public async Task Should_validate_the_directed_interval_and_match_tolerance_defaults()
    {
        var rejected = (await CurvatureSampleReference.Read())["free-curve-invalid"];
        await SurfaceControlNetEditTests.CheckValues(rejected, [1, 1, 1], 0);
        await Assert.That(() => CurveTessellator.Sample(Line, 1, 0, .01)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => CurveTessellator.Sample(Line, 0, double.NaN, .01)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => CurveTessellator.Sample(Line, 0, 0, .01)).Throws<ArgumentOutOfRangeException>();
        var defaulted = CurveTessellator.Sample(Arc, 0, 1, double.NaN, double.PositiveInfinity);
        await Assert.That(defaulted.Points.AsSpan().SequenceEqual(CurveTessellator.Sample(Arc, 0, 1, .05).Points.AsSpan())).IsTrue();
        var oneDegree = CurveTessellator.Sample(Arc, 0, 1, 1, Math.PI / 180);
        await Assert.That(oneDegree.Points.AsSpan().SequenceEqual(CurveTessellator.Sample(Arc, 0, 1, 1, 1e-12).Points.AsSpan())).IsTrue();
    }

    private static async Task CheckNative(CurvePolylineSampling samples, string key)
    {
        var expected = (await CurvatureSampleReference.Read())[key];
        await SurfaceControlNetEditTests.CheckValues(samples.Points.SelectMany(point => new[] { point.X, point.Y, point.Z }).ToArray(),
            expected, 1e-11);
        await Assert.That(samples.Limit).IsEqualTo(EdgeSamplingLimitReason.None);
    }
}
