namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("self-folded-ribbon")]
    [Arguments("self-closed-ribbon")]
    [Arguments("self-crossing-on-seam")]
    [Arguments("self-varying-rulings")]
    public async Task Should_match_the_pinned_crossings_of_folded_and_closed_surfaces(string name)
    {
        var native = (await ReadObservations())[name];
        var surface = ReadSelfIntersectingSurface(name);

        var result = surface.IntersectSelf();

        await Assert.That(result.Curves.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.Points.Length + result.Junctions.Length + result.Overlaps.Length).IsEqualTo(0);
        var section = result.Curves[0];
        await Assert.That(native[1]).IsEqualTo(1d);
        await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.Crossing);
        var curve = section.Curve;
        var nativeStart = new Point3d(native[2], native[3], native[4]);
        var nativeEnd = new Point3d(native[5], native[6], native[7]);
        var a = curve.Evaluate(curve.DomainStart);
        var b = curve.Evaluate(curve.DomainEnd);
        var parityTolerance = name == "self-folded-ribbon" ? 2e-4 : 2 * Tolerance;
        await Assert.That(Math.Min(a.Z, b.Z)).IsEqualTo(0d).Within(Tolerance);
        await Assert.That(Math.Max(a.Z, b.Z)).IsEqualTo(2d).Within(Tolerance);
        foreach (var point in new[] { a, b })
            await Assert.That(new Point3d(point.X, point.Y, 0).OffsetFrom(new(nativeStart.X, nativeStart.Y, 0)).Length)
                .IsLessThanOrEqualTo(parityTolerance);
        foreach (var reference in new[] { nativeStart, nativeEnd })
            await Assert.That(a.Along(b.OffsetFrom(a), Math.Clamp((reference.Z - a.Z) / (b.Z - a.Z), 0, 1))
                .OffsetFrom(reference).Length).IsLessThanOrEqualTo(parityTolerance);
        await VerifySelfLifts(surface, section, Full, Full);
    }

    [Test]
    public async Task Should_keep_operand_assignment_and_clip_the_self_crossing_to_both_windows()
    {
        var surface = ReadSelfIntersectingSurface("self-varying-rulings");
        var later = new Bounds2d(.1, .2, .95, .7);
        var earlier = new Bounds2d(.05, .4, .6, .9);

        var result = surface.IntersectSelf(firstDomain: later, secondDomain: earlier);

        await Assert.That(result.Curves.Length).IsEqualTo(1);
        var section = result.Curves[0];
        await Assert.That(section.FirstParameters.Evaluate(section.Curve.DomainStart).X).IsEqualTo(5d / 6).Within(Tolerance);
        await Assert.That(section.SecondParameters.Evaluate(section.Curve.DomainStart).X).IsEqualTo(1d / 6).Within(Tolerance);
        var a = section.Curve.Evaluate(section.Curve.DomainStart).Z;
        var b = section.Curve.Evaluate(section.Curve.DomainEnd).Z;
        await Assert.That(Math.Min(a, b)).IsEqualTo(.8).Within(Tolerance);
        await Assert.That(Math.Max(a, b)).IsEqualTo(1.4).Within(Tolerance);
        await VerifySelfLifts(surface, section, later, earlier);
    }

    [Test]
    public async Task Should_exclude_a_whole_closed_seam_and_keep_partial_or_incompatible_witnesses()
    {
        double[] knots = [0, 0, .25, .5, .75, 1, 1];
        var domain = new Bounds2d(-2, 10, 3, 14);
        var stay = new BSplineCurve(1, [new(10, 0, 0), new(11, 0, 0), new(12, 0, 0), new(13, 0, 0), new(14, 0, 0)], knots);
        var first = new BSplineCurve(1, stay.ControlPoints.ToArray().Select(p => new Point3d(-2, p.X, 0)).ToArray(), knots);
        var last = new BSplineCurve(1, stay.ControlPoints.ToArray().Select(p => new Point3d(3, p.X, 0)).ToArray(), knots);
        var partial = last.ControlPoints.ToArray();
        partial[1] = new(2.5, 11, 0);
        var weights = new BSplineCurve(1, last.ControlPoints, knots, [1, 1, 2, 1, 1]);

        await Assert.That(SurfaceIntersections.IsSplineClosureSection(first, last, domain, true, false)).IsTrue();
        await Assert.That(SurfaceIntersections.IsSplineClosureSection(last, first, domain, true, false)).IsTrue();
        await Assert.That(SurfaceIntersections.IsSplineClosureSection(first, last, domain, false, false)).IsFalse();
        await Assert.That(SurfaceIntersections.IsSplineClosureSection(first, new(1, partial, knots), domain, true, false)).IsFalse();
        await Assert.That(SurfaceIntersections.IsSplineClosureSection(first, weights, domain, true, false)).IsFalse();
    }

    [Test]
    public async Task Should_skip_a_shared_injective_surface_without_reporting_an_overlap()
    {
        var surface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 1), new(1, 0, 1), new(1, 1, 3)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var hit = surface.IntersectSelf();
        await Assert.That(hit.Curves.Length + hit.Points.Length + hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
    }

    private static async Task VerifySelfLifts(BSplineSurface surface, SplineSurfaceIntersectionCurve section,
        Bounds2d first, Bounds2d second)
    {
        var curve = section.Curve;
        for (var i = 0; i <= 10; i++)
        {
            var t = double.Lerp(curve.DomainStart, curve.DomainEnd, i / 10d);
            var point = curve.Evaluate(t);
            var a = section.FirstParameters.Evaluate(t);
            var b = section.SecondParameters.Evaluate(t);
            await Assert.That(first.Contains(new(a.X, a.Y), 1e-12)).IsTrue();
            await Assert.That(second.Contains(new(b.X, b.Y), 1e-12)).IsTrue();
            await Assert.That(Math.Abs(a.X - b.X)).IsGreaterThan(.1);
            await Assert.That(point.OffsetFrom(surface.Evaluate(a.X, a.Y)).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(point.OffsetFrom(surface.Evaluate(b.X, b.Y)).Length).IsLessThanOrEqualTo(Tolerance);
        }
    }

    private static BSplineSurface ReadSelfIntersectingSurface(string name)
    {
        var lift = new BSplineCurve(1, [default, new(0, 0, 2)], [0, 0, 1, 1]);
        if (name == "self-folded-ribbon")
        {
            var points = new Point3d[101];
            for (var i = 0; i < points.Length; i++)
            {
                var x = -2 + 4d * i / 100;
                var l = Math.Sqrt(1 + x * x);
                points[i] = new(x - 2 * x / l, x * x / 2 + 2 / l, 0);
            }
            var path = BSplineCurve.Interpolate(points, parameterization: SplineInterpolationParameterization.ChordLength);
            return BSplineSurface.CreateTranslationalSweep(path, lift);
        }
        if (name == "self-varying-rulings")
        {
            Point2d[] profile = [new(-1, -1), new(1, 1), new(-1, 1), new(1, -1)];
            var points = new Point3d[8];
            for (var i = 0; i < profile.Length; i++)
            {
                var p = profile[i];
                points[2 * i] = new(p.X, p.Y, 0);
                points[2 * i + 1] = new(p.X, p.Y, 2 + .2 * p.X);
            }
            return new(1, 1, points, [0, 0, 1d / 3, 2d / 3, 1, 1], [0, 0, 1, 1]);
        }
        var start = name == "self-crossing-on-seam" ? 0 : Math.PI / 2;
        var samples = new Point3d[16];
        for (var i = 0; i < samples.Length; i++)
        {
            var angle = start + Math.Tau * i / samples.Length;
            samples[i] = new(10 * Math.Sin(angle), 10 * Math.Sin(angle) * Math.Cos(angle), 0);
        }
        return BSplineSurface.CreateTranslationalSweep(BSplineCurve.InterpolateClosed(samples), lift);
    }
}
