using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class IgesSplineConverterTests
{
    private static readonly double[] Standard = [0, 0, 0, .5, 1, 1, 1];
    private static readonly double[] Uniform = [0, 1, 2, 3, 4, 5, 6, 7];
    private static readonly double[] OverfullEnds = [0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 2];
    private static readonly double[] CurveFractions = [0, .16, .37, .64, .86, 1];

    [Test]
    [Arguments("equal")]
    [Arguments("trim")]
    [Arguments("junk")]
    [Arguments("repair")]
    [Arguments("overfull")]
    public async Task Should_match_entity_126_clamping_and_weighted_knot_repairs(string key)
    {
        (double[] Knots, double[] Weights, (double Start, double End) Bounds) data = key switch
        {
            "equal" => (Standard, [4, 4, 4, 4], (0, 1)),
            "trim" => (Uniform, [1, .75, 1.2, 1.5, .8], (2.2, 4.6)),
            "junk" => ([-1, 0, 0, 1, 1, 2], [1, 1, 1], (0, 1)),
            "repair" => (OverfullEnds, Enumerable.Range(0, 8).Select(i => .5 + .23 * i).ToArray(), (0, 2)),
            "overfull" => ([0, 0, 0, 1, 1, 1, 1, 1, 2, 2, 2], [], (0, 2)),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var (knots, weights, bounds) = data;
        var controls = CurveControls(knots.Length - 3);
        var originalKnots = knots.ToArray();
        var originalPoints = controls.ToArray();
        var originalWeights = weights.ToArray();
        var result = IgesSplineConverter.ImportCurve(2, controls, knots, bounds, weights);
        var reference = (await LoftCircleMatchingTests.ReadNative())[$"iges-curve-{key}"];
        await Assert.That(result.Degree).IsEqualTo((int)reference[0]);
        await Assert.That(result.ControlPoints.Length).IsEqualTo((int)reference[1]);
        await Assert.That(!result.Weights.IsEmpty).IsEqualTo(reference[2] == 1);
        await Assert.That(reference[3]).IsEqualTo(1d);
        var offset = 4;
        for (var i = 0; i < result.Knots.Length; i++)
            await Assert.That(result.Knots[i]).IsEqualTo(reference[offset++]);
        for (var i = 0; i < result.ControlPoints.Length; i++)
        {
            var weight = result.Weights.IsEmpty ? 1 : result.Weights[i];
            await CheckControl(reference, offset, result.ControlPoints[i], weight);
            offset += 4;
        }
        var unclamped = key == "trim" ? BSplineCurve.CreateUnclamped(2, controls, knots, weights) : null;
        var portable = CurveConverter.ToKernel(CurveConverter.ToRecord(result));
        for (var i = 0; i < CurveFractions.Length; i++)
        {
            var parameter = double.Lerp(bounds.Start, bounds.End, CurveFractions[i]);
            var point = result.Evaluate(parameter);
            await CheckPoint(reference, offset + 3 * i, point);
            await Assert.That(point.OffsetFrom(portable.Evaluate(parameter)).Length).IsLessThan(2e-13);
            if (unclamped is not null)
                await Assert.That(point.OffsetFrom(unclamped.Evaluate(parameter)).Length).IsLessThan(2e-13);
        }
        await Assert.That(knots.SequenceEqual(originalKnots)).IsTrue();
        await Assert.That(controls.SequenceEqual(originalPoints)).IsTrue();
        await Assert.That(weights.SequenceEqual(originalWeights)).IsTrue();
    }

    [Test]
    public async Task Should_import_planar_entities_without_a_spatial_sentinel()
    {
        var points = CurveControls(4).Select(p => new Point2d(p.X, p.Y)).ToArray();
        var imported = IgesSplineConverter.ImportCurve2d(2, points, Standard, (.18, .79), [1, 2, .001, 100]);
        await Assert.That(imported is HomogeneousBSplineCurve2d).IsTrue();
        var curve = (HomogeneousBSplineCurve2d)imported;
        var reference = (await LoftCircleMatchingTests.ReadNative())["iges-curve-planar"];
        await Assert.That(reference[2]).IsEqualTo(1d);
        await Assert.That(reference[3]).IsEqualTo(0d);
        var offset = 4;
        for (var i = 0; i < curve.Knots.Length; i++)
            await Assert.That(curve.Knots[i]).IsEqualTo(reference[offset++]);
        for (var i = 0; i < curve.ControlPoints.Length; i++)
        {
            var point = curve.ControlPoints[i];
            await CheckControl(reference, offset, new(point.Numerator.X / point.Weight, point.Numerator.Y / point.Weight, 0), point.Weight);
            offset += 4;
        }
        var roundTrip = UvCurveConverter.ToKernel(UvCurveConverter.ToRecord(curve));
        for (var i = 0; i < CurveFractions.Length; i++)
        {
            var t = double.Lerp(.18, .79, CurveFractions[i]);
            var point = roundTrip.Evaluate(t);
            await CheckPoint(reference, offset + 3 * i, new(point.X, point.Y, 0));
        }
        await Assert.That(IgesSplineConverter.ImportCurve2d(2, points, Standard, (0, 1), [2, 2, 2, 2]) is BSplineCurve2d)
            .IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_entity_128_control_rows_and_evaluation_after_both_axes_are_processed(bool repair)
    {
        var countU = repair ? 8 : 5;
        var countV = repair ? 7 : 3;
        var (controls, weights) = SurfaceControls(countU, countV);
        var knotsU = repair ? OverfullEnds : Uniform;
        double[] knotsV = repair ? [0, 0, 0, .5, .5, .5, 1, 1, 1] : [-1, -1, .5, 2, 2];
        (double Min, double Max) boundsU = repair ? (0, 2) : (2.2, 4.6);
        (double Min, double Max) boundsV = repair ? (0, 1) : (.1, 1.5);
        var actual = IgesSplineConverter.ImportSurface(2, 1, countU, countV, controls, knotsU, knotsV, boundsU, boundsV, weights);
        var reference = (await LoftCircleMatchingTests.ReadNative())[repair ? "iges-surface-repair" : "iges-surface-trim"];
        await Assert.That(actual.DegreeU).IsEqualTo((int)reference[0]);
        await Assert.That(actual.DegreeV).IsEqualTo((int)reference[1]);
        await Assert.That(actual.ControlPointCountU).IsEqualTo((int)reference[2]);
        await Assert.That(actual.ControlPointCountV).IsEqualTo((int)reference[3]);
        var offset = 4;
        for (var i = 0; i < actual.KnotsU.Length; i++)
            await Assert.That(actual.KnotsU[i]).IsEqualTo(reference[offset++]);
        for (var i = 0; i < actual.KnotsV.Length; i++)
            await Assert.That(actual.KnotsV[i]).IsEqualTo(reference[offset++]);
        for (var i = 0; i < actual.ControlPoints.Length; i++)
        {
            await CheckControl(reference, offset, actual.ControlPoints[i], actual.Weights[i]);
            offset += 4;
        }
        var unclamped = repair ? null : BSplineSurface.CreateUnclamped(2, 1, controls, knotsU, knotsV, weights);
        var portable = SurfaceConverter.ToKernel(SurfaceConverter.ToRecord(actual));
        foreach (var (pu, pv) in new (double U, double V)[] { (0, 0), (.21, .77), (.64, .28), (1, 1) })
        {
            var u = double.Lerp(boundsU.Min, boundsU.Max, pu);
            var v = double.Lerp(boundsV.Min, boundsV.Max, pv);
            var point = actual.Evaluate(u, v);
            await CheckPoint(reference, offset, point);
            offset += 3;
            await Assert.That(point.OffsetFrom(portable.Evaluate(u, v)).Length).IsLessThan(2e-13);
            if (unclamped is not null)
                await Assert.That(point.OffsetFrom(unclamped.Evaluate(u, v)).Length).IsLessThan(2e-13);
        }
    }

    [Test]
    public async Task Should_reject_invalid_entries_and_keep_authored_cartesian_coordinates_finite()
    {
        var reference = (await LoftCircleMatchingTests.ReadNative())["iges-refusals"];
        await Assert.That(reference.All(value => value == 1)).IsTrue();
        var controls = CurveControls(4);
        await Assert.That(() => IgesSplineConverter.ImportCurve(0, controls, Standard, (0, 1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => IgesSplineConverter.ImportCurve(18, controls, Standard, (0, 1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => IgesSplineConverter.ImportCurve(2, controls, Standard, (0, 1), [1, .0001, 1, 1]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => IgesSplineConverter.ImportCurve(2, controls, Standard, (0, 1), [1, 101, 1, 1]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => IgesSplineConverter.ImportCurve(2, controls, Standard, (1, 0))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => IgesSplineConverter.ImportCurve(2, controls, Standard.AsSpan(0, 6), (0, 1))).Throws<ArgumentException>();
        await Assert.That(() => IgesSplineConverter.ImportCurve(2, controls, [0, 0, 0, .5, .9, .8, 1], (0, .9)))
            .Throws<ArgumentException>();
        await Assert.That(() => IgesSplineConverter.ImportCurve(2, controls, [0, 0, 0, double.NaN, 1, 1, 1], (0, 1)))
            .Throws<ArgumentException>();
        var surface = SurfaceControls(5, 3);
        await Assert.That(() => IgesSplineConverter.ImportSurface(2, 1, 5, 3, surface.Points, Uniform, [-1, -1, .5, 2, 2],
                (2.2, 4.6), (.1, 2.1), surface.Weights)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => IgesSplineConverter.ImportSurface(2, 1, 5, 3, surface.Points.AsSpan(1), Uniform, [-1, -1, .5, 2, 2],
                (2.2, 4.6), (.1, 1.5))).Throws<ArgumentException>();
        var large = IgesSplineConverter.ImportCurve(1, [new(1e308, 0, 0), new(1e308, 2, 0)], [0, 0, 1, 1], (0, 1), [100, 1]);
        await Assert.That(large.ControlPoints[0].X).IsEqualTo(1e308);
        await Assert.That(large.ControlPoints[1]).IsEqualTo(new Point3d(1e308, 2, 0));
    }

    private static Point3d[] CurveControls(int count) => Enumerable.Range(0, count)
        .Select(i => new Point3d(i, .2 * i * i - .3 * i, .1 * i + i % 3)).ToArray();

    private static (Point3d[] Points, double[] Weights) SurfaceControls(int countU, int countV)
    {
        var points = new Point3d[countU * countV];
        var weights = new double[points.Length];
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < countV; j++)
            {
                points[i * countV + j] = new(i + .1 * j, j + .2 * i, .3 * i * i - .15 * j * j + .17 * i * j);
                weights[i * countV + j] = 1 + .13 * i + .18 * j;
            }
        return (points, weights);
    }

    private static async Task CheckControl(double[] reference, int offset, Point3d point, double weight)
    {
        await CheckPoint(reference, offset, point);
        await Assert.That(weight).IsEqualTo(reference[offset + 3]).Within(2e-13);
    }

    private static async Task CheckPoint(double[] reference, int offset, Point3d point) =>
        await Assert.That(point.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(reference, offset)).Length).IsLessThan(3e-12);
}
