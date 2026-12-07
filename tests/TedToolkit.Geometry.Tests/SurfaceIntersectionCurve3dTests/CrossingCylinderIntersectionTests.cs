namespace TedToolkit.Geometry.Tests.SurfaceIntersectionCurve3dTests;

internal sealed partial class RadialPairIntersectionTests
{
    private static readonly CylinderSurface3d VerticalCylinder =
        new(Frame3d.Identity.Translate(new(0, 0, -6)), 2);

    [Test]
    [Arguments("orthogonal")]
    [Arguments("oblique")]
    [Arguments("reversed")]
    [Arguments("height-window")]
    [Arguments("angular-window")]
    [Arguments("separated-windows")]
    public async Task Should_match_the_native_equal_radius_ellipses(string fixture)
    {
        var (axis, seam, a, b) = fixture switch
        {
            "oblique" => (new Vector3d(.8, 0, .6), .37, Whole, Whole),
            "reversed" => (new Vector3d(-.8, 0, -.6), .63, Whole, Whole),
            "height-window" => (new Vector3d(1, 0, 0), .21, new Bounds2d(0, 4.5, Math.Tau, 6.8), new Bounds2d(0, 5.5, Math.Tau, 7.1)),
            "angular-window" => (new Vector3d(1, 0, 0), .31, new Bounds2d(0, 0, 100 * Math.PI / 180, 12), new Bounds2d(20 * Math.PI / 180, 0, 235 * Math.PI / 180, 12)),
            "separated-windows" => (new Vector3d(1, 0, 0), 0d, new Bounds2d(0, 9, Math.Tau, 11), Whole),
            _ => (new Vector3d(1, 0, 0), 0d, Whole, Whole),
        };
        var second = CrossingCylinder(axis, seam);
        var hit = SurfaceIntersections.IntersectCrossingCylinders(VerticalCylinder, a, second, b);
        var native = await ReadNative();
        var key = $"crossing-cylinders-{fixture}";
        var curves = hit.Curves.ToArray();
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        await Assert.That(native[key][1]).IsEqualTo(0);
        await Assert.That(curves.Length == 0).IsEqualTo(native[key][0] == 0);
        for (var i = 0; i < native[key][0]; i++)
        {
            var row = native[$"{key}-{i}"];
            for (var j = 1; j < row.Length; j += 3)
                await Close(SpatialGap(curves, ReadPoint(row, j), a.U.Min), 0, 2e-6);
        }
        foreach (var curve in curves)
        {
            await Assert.That(curve.IsTangent).IsFalse();
            await Assert.That(curve.Curve.Degree).IsEqualTo(2);
            await CheckLifts(hit, curve);
        }
        await CheckImplicitCoverage(hit, a, second, b);
    }

    [Test]
    public async Task Should_preserve_both_steinmetz_ellipses_and_their_two_crossing_nodes()
    {
        var hit = SurfaceIntersections.IntersectCrossingCylinders(VerticalCylinder, Whole,
            CrossingCylinder(new(1, 0, 0), 0), Whole);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(4);
        foreach (var y in new[] { -2d, 2d })
        {
            var point = new Point3d(0, y, 0);
            var hits = curves.Where(piece => SpatialGap([piece], point, 0) <= 1e-10).ToArray();
            await Assert.That(hits.Length).IsEqualTo(y > 0 ? 4 : 2);
            var branches = hits.Select(piece => piece.Curve.Evaluate(piece.Curve.DomainStart +
                .25 * (piece.Curve.DomainEnd - piece.Curve.DomainStart))).Select(p => Math.Sign(p.X * p.Z)).Distinct();
            await Assert.That(branches.Order().SequenceEqual([-1, 1])).IsTrue();
        }
    }

    [Test]
    public async Task Should_keep_the_two_isolated_contacts_at_the_height_limit()
    {
        var hit = SurfaceIntersections.IntersectCrossingCylinders(VerticalCylinder, new(0, 8, Math.Tau, 9),
            CrossingCylinder(new(1, 0, 0), 0), Whole);
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        var points = hit.Points.ToArray().OrderBy(point => point.Point.X).ToArray();
        await Assert.That(points.Length).IsEqualTo(2);
        await Close(points[0].Point.OffsetFrom(new(-2, 0, 2)).Length, 0, 1e-10);
        await Close(points[1].Point.OffsetFrom(new(2, 0, 2)).Length, 0, 1e-10);
        foreach (var point in points)
            await CheckPoint(hit, point);
    }

    [Test]
    public async Task Should_bound_lifts_after_swapping_the_cylinders_and_shifting_their_seams()
    {
        var firstDomain = new Bounds2d(.3, 3, .3 + Math.Tau, 9);
        var secondDomain = new Bounds2d(.7, 2, .7 + Math.Tau, 10);
        var second = CrossingCylinder(new(.8, 0, .6), .43);
        var ordered = SurfaceIntersections.IntersectCrossingCylinders(VerticalCylinder, firstDomain, second, secondDomain);
        var swapped = SurfaceIntersections.IntersectCrossingCylinders(second, secondDomain, VerticalCylinder, firstDomain);
        await CheckImplicitCoverage(ordered, firstDomain, second, secondDomain);
        foreach (var curve in swapped.Curves.ToArray())
        {
            await CheckLifts(swapped, curve);
            for (var i = 0; i <= 12; i++)
            {
                var range = new ParameterInterval(curve.Curve.DomainStart, curve.Curve.DomainEnd);
                await Close(SpatialGap(ordered.Curves.ToArray(), curve.Curve.Evaluate(range.Evaluate(i / 12d)), firstDomain.U.Min), 0, 1e-9);
            }
        }
    }

    [Test]
    public async Task Should_include_axis_and_radius_roundoff_in_the_lift_bound()
    {
        var orthogonal = CrossingCylinder(new(1, 0, 0), .24);
        var offset = new CylinderSurface3d(orthogonal.Frame.Translate(new(0, 1.25e-7, 0)), 2 + 1.25e-7);
        var hit = SurfaceIntersections.IntersectCrossingCylinders(VerticalCylinder, Whole, offset, Whole);
        await Assert.That(hit.Curves.Length).IsEqualTo(4);
        foreach (var curve in hit.Curves.ToArray())
        {
            await Assert.That(curve.LiftDeviationBound).IsGreaterThan(1e-8);
            await CheckLifts(hit, curve);
        }
    }

    private static CylinderSurface3d CrossingCylinder(Vector3d axis, double seam)
    {
        var y = new Vector3d(0, 1, 0);
        var radial = y.Scale(Math.Cos(seam)).Add(axis.Cross(y).Scale(Math.Sin(seam)));
        if (!Frame3d.TryCreateFromStep(default(Point3d).Along(axis, -6), axis, radial, out var frame))
            throw new InvalidOperationException("Invalid cylinder fixture frame.");
        return new(frame, 2);
    }

    private static async Task CheckImplicitCoverage(RadialSurfaceIntersection hit, Bounds2d a, CylinderSurface3d second, Bounds2d b)
    {
        var axis = second.Frame.ZAxis;
        var curves = hit.Curves.ToArray();
        for (var branch = -1; branch <= 1; branch += 2)
        {
            for (var i = 0; i < 720; i++)
            {
                var angle = i * Math.Tau / 720;
                var (sin, cos) = Math.SinCos(angle);
                var point = new Point3d(2 * cos, 2 * sin, 2 * cos * (axis.Z + branch) / axis.X);
                var uv = second.Frame.ToLocal(point);
                var secondAngle = PositiveAngle(Math.Atan2(uv.Y, uv.X));
                var insideFirst = InAngularWindow(a.U, angle) && a.V.Contains(point.Z + 6, 1e-11);
                var insideSecond = InAngularWindow(b.U, secondAngle) && b.V.Contains(uv.Z, 1e-11);
                if (insideFirst && insideSecond)
                    await Close(SpatialGap(curves, point, a.U.Min), 0, 1e-9);
            }
        }
    }

    private static bool InAngularWindow(ParameterInterval angles, double angle)
    {
        var offset = PositiveAngle(angle - angles.Min);
        return offset <= angles.Length + 1e-11 || offset >= Math.Tau - 1e-11;
    }

    private static double SpatialGap(RadialSurfaceIntersectionCurve[] curves, Point3d point, double seam)
    {
        var angle = PositiveAngle(Math.Atan2(point.Y, point.X) - seam);
        var u = ConicSplineForm.ParameterAtAngle(angle);
        var gap = double.PositiveInfinity;
        foreach (var piece in curves)
        {
            var curve = piece.Curve;
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            if (range.Contains(u, 1e-8))
                gap = Math.Min(gap, curve.Evaluate(range.Clamp(u)).OffsetFrom(point).Length);
            if (angle <= 1e-8 || Math.Tau - angle <= 1e-8)
            {
                var other = angle <= 1e-8 ? 4d : 0d;
                if (range.Contains(other, 1e-8))
                    gap = Math.Min(gap, curve.Evaluate(range.Clamp(other)).OffsetFrom(point).Length);
            }
        }
        return gap;
    }

    private static double PositiveAngle(double angle)
    {
        var wrapped = angle % Math.Tau;
        return wrapped < 0 ? wrapped + Math.Tau : wrapped;
    }
}
