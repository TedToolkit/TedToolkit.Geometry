using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.CurveOperationsTests;

internal sealed class SampleCurvatureTests
{
    /// <summary>Checks the authored curve bounds and the rational chart used for bare conics.</summary>
    [Test]
    [Arguments("circle", .27, 2.21, 8)]
    [Arguments("ellipse", 5.7, 8.1, 9)]
    [Arguments("full", .5, .5 + Math.Tau, 9)]
    [Arguments("two-turn-bounds", 0d, 2 * Math.Tau, 7)]
    [Arguments("line", -1.25, 1.6, 6)]
    [Arguments("single-parameter", .25, .25, 2)]
    [Arguments("straight", 0d, 1d, 5)]
    [Arguments("polyline", 0d, 3d, 7)]
    [Arguments("weighted", .07, .86, 7)]
    public async Task Should_match_portable_curve_samples(string name, double start, double end, int count)
    {
        var actual = CurveOperations.SampleCurvature(ReadCurve(name), start, end, count);
        await CurvatureSampleReference.Check($"ops-curvature-{name}", actual);
    }

    /// <summary>Checks that a near-zero angular width above the chart rounding threshold uses the native wrapped curve.</summary>
    [Test]
    public async Task Should_match_an_arc_with_nearly_equal_angle_bounds()
    {
        var actual = CurveOperations.SampleCurvature(ReadCurve("circle"), .25, .2500000001, 5);
        // Adjacent representable knots in the degree chart limit the accuracy of the station fractions here.
        await CurvatureSampleReference.Check("ops-curvature-short-bounds", actual, tolerance: 8e-6);
    }

    /// <summary>Checks inclusive station limits and the locations of both endpoint samples.</summary>
    [Test]
    public async Task Should_accept_the_native_maximum_count()
    {
        var samples = CurveOperations.SampleCurvature(ReadCurve("line"), 0, 1, 2000);
        var expected = (await CurvatureSampleReference.Read())["ops-curvature-max"];
        await Assert.That(samples.Length).IsEqualTo((int)expected[0]);
        await Assert.That(samples[0].Point.X).IsEqualTo(expected[1]);
        await Assert.That(samples[^1].Point.X).IsEqualTo(expected[2]);
    }

    /// <summary>Checks rejection of bad counts, unordered or nonfinite bounds, and invalid conic or spline data.</summary>
    [Test]
    public async Task Should_reject_inputs_refused_by_the_native_portable_query()
    {
        var line = ReadCurve("line");
        var circle = (CircleRecord)ReadCurve("circle");
        var signed = new HomogeneousSplineCurveRecord(1, [new(default, 1), new(new(1, 0, 0), -1)], [0, 0, 1, 1]);
        var expected = (await CurvatureSampleReference.Read())["ops-curvature-invalid"];
        Action[] rejected =
        [
            () => CurveOperations.SampleCurvature(line, 0, 1, 1),
            () => CurveOperations.SampleCurvature(line, 0, 1, 2001),
            () => CurveOperations.SampleCurvature(line, 0, double.NaN, 5),
            () => CurveOperations.SampleCurvature(line, 1, 0, 5),
            () => CurveOperations.SampleCurvature(signed, 0, .25, 5),
            () => CurveOperations.SampleCurvature(circle with { Radius = 0 }, 0, 1, 5),
            () => CurveOperations.SampleCurvature(circle with { XAxis = new(2, 0, 0) }, 0, 1, 5),
        ];
        await Assert.That(expected.Length).IsEqualTo(rejected.Length);
        await Assert.That(expected.All(flag => flag == 1)).IsTrue();
        foreach (var query in rejected)
            await Assert.That(query).Throws<ArgumentException>();
    }

    /// <summary>Checks the conic chart refusing identical bounds and an inexact near-full arc.</summary>
    [Test]
    public async Task Should_reject_the_native_conic_boundary_failures()
    {
        var circle = ReadCurve("circle");
        var expected = (await CurvatureSampleReference.Read())["ops-curvature-conic-limits"];
        await Assert.That(expected.SequenceEqual([1d, 0d, 1d, 0d])).IsTrue();
        Action zero = () => CurveOperations.SampleCurvature(circle, .25, .25, 5);
        Action nearFull = () => CurveOperations.SampleCurvature(circle, .25, .25 + Math.Tau - 1e-5, 5);
        await Assert.That(zero).Throws<ArgumentOutOfRangeException>();
        await Assert.That(nearFull).Throws<ArgumentException>();
    }

    private static CurveRecord ReadCurve(string name) => name switch
    {
        "circle" or "two-turn-bounds" => PortableCurvatureGeometry.Circle,
        "ellipse" or "full" => new EllipseRecord(new(1, -2, .5), new(1, 0, 0), new(0, 1, 0), 4, 2),
        "line" or "single-parameter" => new SegmentRecord(new(1, 0, 2), new(4, 2, 5)),
        "straight" => new SplineCurveRecord(2, [default, new(5, 5, 0), new(10, 10, 0)], [0, 0, 0, 1, 1, 1], []),
        "polyline" => new PolylineRecord([default, new(1, 0, 0), new(1, 0, 0), new(2, 2, 0)]),
        "weighted" => CurveConverter.ToRecord(CurvatureSampleReference.Curve("arc")),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };
}
