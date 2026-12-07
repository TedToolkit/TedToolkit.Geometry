using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableSplineUtilityTests
{
    [Test]
    [Arguments("uniform", SplineInterpolationParameterization.Uniform)]
    [Arguments("chord", SplineInterpolationParameterization.ChordLength)]
    [Arguments("centripetal", SplineInterpolationParameterization.Centripetal)]
    [Arguments("repeat", SplineInterpolationParameterization.Uniform)]
    public async Task Should_match_portable_cubic_construction_for_each_spacing_mode(string key, SplineInterpolationParameterization mode)
    {
        var points = CanonicalSplineTests.Points().Select(p => new Coordinate3(p.X, p.Y, p.Z)).ToArray();
        if (key == "repeat")
            points = [points[0], points[0], points[2], points[3]];
        var curve = (BSplineCurve)CurveConverter.ToKernel(CurveOperations.InterpolateCubic(points, mode));
        await CanonicalSplineTests.CheckCurve(curve, (await LoftCircleMatchingTests.ReadNative())[$"portable-spline-{key}"]);
        if (mode == SplineInterpolationParameterization.Uniform)
            for (var i = 0; i < points.Length; i++)
                await Assert.That(curve.Evaluate(i / (double)(points.Length - 1)).OffsetFrom(new(points[i].X, points[i].Y, points[i].Z)).Length)
                    .IsLessThan(2e-12);
    }

    [Test]
    public async Task Should_make_portable_splines_compatible_and_keep_each_parameterized_shape()
    {
        var points = CanonicalSplineTests.Points();
        var line = new BSplineCurve(1, points.AsSpan(0, 2), [-2, -2, 3, 3]);
        var rational = new BSplineCurve(2, points.AsSpan(1), [0, 0, 0, .43, 1, 1, 1], [.75, 1.2, 1.5, .8]);
        var first = (SplineCurveRecord)CurveConverter.ToRecord(line);
        var second = (SplineCurveRecord)CurveConverter.ToRecord(rational);
        var results = CurveOperations.MakeSplineCurvesCompatible([first, second]);
        var a = (BSplineCurve)CurveConverter.ToKernel(results[0]);
        var b = (BSplineCurve)CurveConverter.ToKernel(results[1]);
        var expected = await LoftCircleMatchingTests.ReadNative();
        await CanonicalSplineTests.CheckCurve(a, expected["portable-spline-compat-first"]);
        await CanonicalSplineTests.CheckCurve(b, expected["portable-spline-compat-second"]);
        await Assert.That(a.Knots.SequenceEqual(b.Knots)).IsTrue();
        await Assert.That(a.Evaluate(.34).OffsetFrom(line.Evaluate(-.3)).Length).IsLessThan(2e-12);
        await Assert.That(b.Evaluate(.34).OffsetFrom(rational.Evaluate(.34)).Length).IsLessThan(2e-12);
        await Assert.That(first.Degree).IsEqualTo(1);
    }

    [Test]
    public async Task Should_report_position_continuity_at_a_corner_and_match_input_refusals()
    {
        var reference = await LoftCircleMatchingTests.ReadNative();
        var curve = (SplineCurveRecord)CurveConverter.ToRecord(new BSplineCurve(1,
            [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, .5, 1, 1]));
        var continuity = CurveOperations.EvaluateContinuity(curve, .5);
        await Assert.That(reference["portable-spline-continuity"][0]).IsEqualTo(2d);
        await Assert.That(continuity.Parametric).IsEqualTo(CurveContinuityOrder.Position);
        await Assert.That(continuity.Geometric).IsEqualTo(CurveContinuityOrder.Position);
        await Assert.That(reference["portable-spline-refusals"].All(flag => flag == 1)).IsTrue();
        Coordinate3[] points = [default, default, new(1, 2, 3), new(4, 5, 6)];
        await Assert.That(() => CurveOperations.InterpolateCubic(points.AsSpan(1), SplineInterpolationParameterization.Uniform))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => CurveOperations.InterpolateCubic(points, SplineInterpolationParameterization.ChordLength)).Throws<ArgumentException>();
        await Assert.That(() => CurveOperations.InterpolateCubic(points, SplineInterpolationParameterization.Centripetal)).Throws<ArgumentException>();
        await Assert.That(() => CurveOperations.MakeSplineCurvesCompatible([curve])).Throws<ArgumentException>();
        await Assert.That(() => CurveOperations.EvaluateContinuity(curve, 1.01)).Throws<ArgumentOutOfRangeException>();
    }
}
