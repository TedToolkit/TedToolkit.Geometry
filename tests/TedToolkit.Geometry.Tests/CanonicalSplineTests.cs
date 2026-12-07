using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class CanonicalSplineTests
{
    [Test]
    [Arguments(false, "canonical-default")]
    [Arguments(true, "canonical-trim")]
    public async Task Should_match_natural_and_supplied_curve_bounds(bool explicitTrim, string key)
    {
        var points = Points();
        double[] weights = [1, .75, 1.2, 1.5, .8];
        var original = BSplineCurve.CreateUnclamped(2, points, [0, 1, 2, 3, 4, 5, 6, 7], weights);
        var curve = CanonicalSplineConverter.CreateCurve(2, points,
            new([0, 1, 2, 3, 4, 5, 6, 7], [1, 1, 1, 1, 1, 1, 1, 1]),
            explicitTrim ? new(2.2, 4.6) : null, weights);
        var expected = (await LoftCircleMatchingTests.ReadNative())[key];
        await CheckCurve(curve, expected);
        await Assert.That(curve.DomainStart).IsEqualTo(explicitTrim ? 2.2 : 2);
        await Assert.That(curve.DomainEnd).IsEqualTo(explicitTrim ? 4.6 : 5);
        await Assert.That(curve.Evaluate(3.2).OffsetFrom(original.Evaluate(3.2)).Length).IsLessThan(2e-13);
    }

    [Test]
    public async Task Should_convert_planar_canonical_data_and_keep_the_trim()
    {
        var points = Points()[..4].Select(p => new Point2d(p.X, p.Y)).ToArray();
        var curve = (HomogeneousBSplineCurve2d)CanonicalSplineConverter.CreateCurve2d(2, points,
            new([0, .5, 1], [3, 1, 3]), new(.2, .8), [1, .75, 1.2, 1.5]);
        var expected = (await LoftCircleMatchingTests.ReadNative())["canonical-planar"];
        await Assert.That(curve.Degree).IsEqualTo((int)expected[0]);
        await Assert.That(curve.ControlPoints.Length).IsEqualTo((int)expected[1]);
        await Assert.That(expected[2]).IsEqualTo(1d);
        await Assert.That(expected[3]).IsEqualTo(0d);
        var offset = 4;
        for (var i = 0; i < curve.Knots.Length; i++)
            await Assert.That(curve.Knots[i]).IsEqualTo(expected[offset++]);
        for (var i = 0; i < curve.ControlPoints.Length; i++)
        {
            var control = curve.ControlPoints[i];
            var p = new Point3d(control.Numerator.X / control.Weight, control.Numerator.Y / control.Weight, 0);
            await Assert.That(p.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, offset)).Length).IsLessThan(2e-13);
            await Assert.That(control.Weight).IsEqualTo(expected[offset + 3]).Within(2e-13);
            offset += 4;
        }
        var midpoint = curve.Evaluate(.2 + .37 * .6);
        var reference = AdvancedSplineGeometryParityTests.ReadPoint(expected, offset + 6);
        await Assert.That(midpoint.DistanceTo(new(reference.X, reference.Y))).IsLessThan(2e-13);
    }

    [Test]
    public async Task Should_bound_expansion_by_control_count_even_with_a_huge_or_unused_tail()
    {
        var points = Points()[..2];
        var huge = CanonicalSplineConverter.CreateCurve(1, points, new([0, 1], [2, int.MaxValue]));
        var trimmed = CanonicalSplineConverter.CreateCurve(1, points, new([0, 1, 8, 9], [2, 2, 1, 0]), new(.2, .8));
        var expected = await LoftCircleMatchingTests.ReadNative();
        await CheckCurve(huge, expected["canonical-huge-tail"]);
        await CheckCurve(trimmed, expected["canonical-ignored-tail"]);
        await Assert.That(huge.Knots.SequenceEqual([0, 0, 1, 1])).IsTrue();
        await Assert.That(trimmed.Knots.SequenceEqual([.2, .2, .8, .8])).IsTrue();
    }

    [Test]
    [Arguments(true, "canonical-surface-trim")]
    [Arguments(false, "canonical-surface-unit")]
    public async Task Should_infer_surface_dimensions_and_apply_the_near_unit_weight_rule(bool trimmed, string key)
    {
        var points = Enumerable.Range(0, 6).Select(i => new Point3d(i / 3, i % 3, .3 * (i * i))).ToArray();
        double[] weights = trimmed ? [1, .8, 1.2, 1.3, .9, 1.5] : [1, 1 + 5e-13, 1 - 5e-13, 1, 1, 1];
        var actual = CanonicalSplineConverter.CreateSurface(1, 2, points, new([0, 1], [2, 2]), new([-2, 3], [3, 3]),
            trimmed ? new(.15, -1.1, .8, 2.2) : null, weights);
        var expected = (await LoftCircleMatchingTests.ReadNative())[key];
        await Assert.That(actual.DegreeU).IsEqualTo((int)expected[0]);
        await Assert.That(actual.DegreeV).IsEqualTo((int)expected[1]);
        await Assert.That(actual.ControlPointCountU).IsEqualTo((int)expected[2]);
        await Assert.That(actual.ControlPointCountV).IsEqualTo((int)expected[3]);
        await Assert.That(actual.Weights.IsEmpty).IsEqualTo(!trimmed);
        var offset = 4;
        for (var i = 0; i < actual.KnotsU.Length; i++)
            await Assert.That(actual.KnotsU[i]).IsEqualTo(expected[offset++]);
        for (var i = 0; i < actual.KnotsV.Length; i++)
            await Assert.That(actual.KnotsV[i]).IsEqualTo(expected[offset++]);
        for (var i = 0; i < actual.ControlPoints.Length; i++)
        {
            var weight = actual.Weights.IsEmpty ? 1 : actual.Weights[i];
            await Assert.That(actual.ControlPoints[i].OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, offset)).Length)
                .IsLessThan(2e-12);
            await Assert.That(weight).IsEqualTo(expected[offset + 3]).Within(2e-13);
            offset += 4;
        }
        foreach (var (u, v) in new (double U, double V)[] { (0, 0), (.21, .77), (.64, .28), (1, 1) })
        {
            var p = actual.Evaluate(double.Lerp(actual.DomainU.Start, actual.DomainU.End, u),
                double.Lerp(actual.DomainV.Start, actual.DomainV.End, v));
            await Assert.That(p.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, offset)).Length).IsLessThan(2e-12);
            offset += 3;
        }
    }

    [Test]
    public async Task Should_reject_inconsistent_knot_runs_and_huge_surface_dimensions_before_expansion()
    {
        var expected = (await LoftCircleMatchingTests.ReadNative())["canonical-refusals"];
        await Assert.That(expected.All(flag => flag == 1)).IsTrue();
        var points = Points()[..2];
        await Assert.That(() => CanonicalSplineConverter.CreateCurve(1, points, new([0, 1], [2]))).Throws<ArgumentException>();
        await Assert.That(() => CanonicalSplineConverter.CreateCurve(1, points, new([0, 1], [2, 1]))).Throws<ArgumentException>();
        await Assert.That(() => CanonicalSplineConverter.CreateCurve(1, points, new([0, 1], [int.MaxValue, 2])))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => CanonicalSplineConverter.CreateCurve(1, points, new([0, 1], [2, 2]), weights: [1]))
            .Throws<ArgumentException>();
        await Assert.That(() => CanonicalSplineConverter.CreateCurve(1, points, new([0, 1], [-1, 2])))
            .Throws<ArgumentException>();
        await Assert.That(() => CanonicalSplineConverter.CreateSurface(1, 2, new Point3d[6],
                new([0, 1], [2, int.MaxValue]), new([-2, 3], [3, 3]))).Throws<ArgumentException>();
        await Assert.That(() => CanonicalSplineConverter.CreateSurface(1, 2, new Point3d[5],
                new([0, 1], [2, 2]), new([-2, 3], [3, 3]))).Throws<ArgumentException>();
    }

    internal static Point3d[] Points() => [default, new(1, 2, .4), new(2.5, 1, -.6), new(3, -1, 1.7), new(4, .3, 1.2)];

    internal static async Task CheckCurve(BSplineCurve curve, double[] expected)
    {
        await Assert.That(curve.Degree).IsEqualTo((int)expected[0]);
        await Assert.That(curve.ControlPoints.Length).IsEqualTo((int)expected[1]);
        await Assert.That(curve.Weights.IsEmpty).IsEqualTo(expected[2] == 0);
        var offset = 4;
        for (var i = 0; i < curve.Knots.Length; i++)
            await Assert.That(curve.Knots[i]).IsEqualTo(expected[offset++]).Within(3e-13);
        for (var i = 0; i < curve.ControlPoints.Length; i++)
        {
            var weight = curve.Weights.IsEmpty ? 1 : curve.Weights[i];
            await Assert.That(curve.ControlPoints[i].OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, offset)).Length)
                .IsLessThan(2e-11);
            await Assert.That(weight).IsEqualTo(expected[offset + 3]).Within(2e-13);
            offset += 4;
        }
        foreach (var fraction in new[] { 0d, .16, .37, .64, .86, 1 })
        {
            var point = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, fraction), SplineKnotSide.Left);
            await Assert.That(point.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, offset)).Length).IsLessThan(2e-11);
            offset += 3;
        }
    }
}
