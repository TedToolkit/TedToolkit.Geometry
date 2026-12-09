// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the regular bumped_rib_surfaces fixture in solidcore/src/blend/fillet_geom/tangent_end_rib.rs (#17744).

namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    private const double RibTolerance = 1e-5;
    private const double RibBumpStart = .38;

    /// <summary>Fits the regular section through a bump hidden between supplied witnesses and their midpoints.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_the_regular_rib_between_its_original_stations(bool bumped)
    {
        var (fillet, end, trace) = ReadRegularRib(bumped);
        if (bumped)
        {
            var stationAndMidpointGap = Enumerable.Range(0, 17).Max(i =>
            {
                var t = i / 16d;
                return end.Evaluate(t, .5).OffsetFrom(new Point3d(t - .5, t, 0)).Length;
            });
            await Assert.That(stationAndMidpointGap).IsLessThan(1e-13);
            await Assert.That(Math.Abs(end.Evaluate(.4, .5).X - (.4 - .5))).IsGreaterThan(60 * RibTolerance);
        }
        var success = SurfaceIntersections.TryFitSplineContactTrace(fillet, Full, end, Full, trace,
            SplineContactTraceMode.Crossing, out var section, RibTolerance);
        await Assert.That(success).IsTrue();
        await Assert.That(section!.Kind).IsEqualTo(SplineSectionKind.Crossing);
        await Assert.That(section.Curve.Knots.SequenceEqual(section.FirstParameters.Knots)).IsTrue();
        await Assert.That(section.Curve.Knots.SequenceEqual(section.SecondParameters.Knots)).IsTrue();
        await Assert.That(section.FirstLiftDeviationBound).IsLessThanOrEqualTo(RibTolerance);
        await Assert.That(section.SecondLiftDeviationBound).IsLessThanOrEqualTo(RibTolerance);
        if (bumped)
        {
            await Assert.That(section.Curve.ControlPoints.Length).IsGreaterThan(18);
            await Assert.That(section.Curve.ControlPoints.Length).IsLessThanOrEqualTo(210);
        }
        else
            await Assert.That(section.Curve.ControlPoints.Length).IsEqualTo(18);

        var curve = section.Curve;
        var exactGap = 0d;
        var firstLiftGap = 0d;
        var secondLiftGap = 0d;
        var deflection = 0d;
        for (var i = 0; i <= 512; i++)
        {
            var t = double.Lerp(curve.DomainStart, curve.DomainEnd, i / 512d);
            var point = curve.Evaluate(t);
            var uv = section.FirstParameters.Evaluate(t);
            var st = section.SecondParameters.Evaluate(t);
            var onFillet = fillet.Evaluate(uv.X, uv.Y);
            var onEnd = end.Evaluate(st.X, st.Y);
            var exact = end.Evaluate(st.X, .5);
            exactGap = Math.Max(exactGap, Math.Max(point.OffsetFrom(exact).Length,
                Math.Max(onFillet.OffsetFrom(exact).Length, onEnd.OffsetFrom(exact).Length)));
            firstLiftGap = Math.Max(firstLiftGap, onFillet.OffsetFrom(point).Length);
            secondLiftGap = Math.Max(secondLiftGap, onEnd.OffsetFrom(point).Length);
            deflection = Math.Max(deflection, Math.Abs(point.X - (point.Y - .5)));
        }
        await Assert.That(exactGap).IsLessThanOrEqualTo(RibTolerance);
        await Assert.That(firstLiftGap).IsLessThanOrEqualTo(section.FirstLiftDeviationBound + 1e-12);
        await Assert.That(secondLiftGap).IsLessThanOrEqualTo(section.SecondLiftDeviationBound + 1e-12);
        if (bumped)
            await Assert.That(deflection).IsGreaterThan(60 * RibTolerance);
    }

    /// <summary>Honors cancellation before refining the undersampled rib.</summary>
    [Test]
    public async Task Should_cancel_the_regular_rib_fit()
    {
        var (fillet, end, trace) = ReadRegularRib(bumped: true);
        var canceled = new CancellationToken(canceled: true);
        await Assert.That(() => SurfaceIntersections.TryFitSplineContactTrace(fillet, Full, end, Full, trace,
            SplineContactTraceMode.Crossing, out _, RibTolerance, canceled)).Throws<OperationCanceledException>();
    }

    /// <summary>Uses only distinct representable parameters between the two source stations.</summary>
    [Test]
    [Arguments(4)]
    [Arguments(5)]
    public async Task Should_probe_only_distinct_representable_interior_stations(int divisions)
    {
        const double start = 1;
        var next = Math.BitIncrement(start);
        var end = Math.BitIncrement(next);
        await Assert.That(SurfaceIntersections.ReadInteriorContactStations(new(start, next), divisions).Any()).IsFalse();
        await Assert.That(SurfaceIntersections.ReadInteriorContactStations(new(start, end), divisions).SequenceEqual([next])).IsTrue();
    }

    private static (BSplineSurface Fillet, BSplineSurface End, SplineContactTrace Trace) ReadRegularRib(bool bumped)
    {
        var fillet = BSplineSurface.CreateBilinear(new(-1, 0, 0), new(-1, 1, 0), new(1, 0, 0), new(1, 1, 0));
        double[] knots = [0, 0, 0, 0, .25, RibBumpStart, RibBumpStart + .01, RibBumpStart + .02, RibBumpStart + .03,
            RibBumpStart + .04, .5, .75, 1, 1, 1, 1];
        var points = new Point3d[2 * (knots.Length - 4)];
        for (var i = 0; i < points.Length / 2; i++)
        {
            var y = (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3;
            var x = y - .5 + (bumped && i == 5 ? 1e-3 : 0);
            points[2 * i] = new(x, y, -1);
            points[2 * i + 1] = new(x, y, 1);
        }
        var end = new BSplineSurface(3, 1, points, knots, [0, 0, 1, 1]);
        var samples = new SplineTangentContact[9];
        for (var i = 0; i < samples.Length; i++)
        {
            var s = i / 8d;
            var point = end.Evaluate(s, .5);
            samples[i] = new(new(point, new(s, .5 * (point.X + 1)), new(s, .5)), 0);
        }
        return (fillet, end, new(SplineContactTraceEnd.Boundary, samples, default));
    }
}
