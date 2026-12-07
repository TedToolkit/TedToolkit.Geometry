namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("self-retrace-line")]
    [Arguments("self-retrace-projective")]
    [Arguments("self-retrace-axial-contact")]
    [Arguments("self-retrace-axial-gap")]
    public async Task Should_match_the_pinned_boundary_of_two_visits_to_a_ruled_sheet(string name)
    {
        var native = (await ReadObservations())[name];
        var rational = name == "self-retrace-projective";
        var surface = RetracedRibbon(rational);
        var (first, second) = name switch
        {
            "self-retrace-projective" => (new Bounds2d(.8125, 0, 1, .8125), new Bounds2d(.0625, .375, .25, 1)),
            "self-retrace-axial-contact" => (new(0, 0, .25, .375), new(.75, 0, 1, .5)),
            "self-retrace-axial-gap" => (new(0, 0, .25, .25), new(.75, 0, 1, .5)),
            _ => (Full, Full),
        };

        var hit = surface.IntersectSelf(firstDomain: first, secondDomain: second);

        var hasArea = name is "self-retrace-line" or "self-retrace-projective";
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo((int)native[0]);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(hasArea ? 1 : 0);
        await Assert.That(hit.Points.Length + hit.Junctions.Length).IsEqualTo(0);
        foreach (var curve in curves)
        {
            await Assert.That(curve.Kind).IsEqualTo(hasArea ? SplineSectionKind.CoincidentBoundary : SplineSectionKind.Tangent);
            await CheckRetracedLifts(surface, curve, first, second);
        }
        if (hasArea)
        {
            var expectedFirst = rational ? new Bounds2d(.8125, 0, .9, .625) : new(0, .375, .25, 1);
            var expectedSecond = rational ? new Bounds2d(.0625, .375, .15, 1) : new(.75, 0, 1, .625);
            await Assert.That(hit.Overlaps[0].FirstDomain.Min.DistanceTo(expectedFirst.Min)).IsLessThanOrEqualTo(1e-12);
            await Assert.That(hit.Overlaps[0].FirstDomain.Max.DistanceTo(expectedFirst.Max)).IsLessThanOrEqualTo(1e-12);
            await Assert.That(hit.Overlaps[0].SecondDomain.Min.DistanceTo(expectedSecond.Min)).IsLessThanOrEqualTo(1e-12);
            await Assert.That(hit.Overlaps[0].SecondDomain.Max.DistanceTo(expectedSecond.Max)).IsLessThanOrEqualTo(1e-12);
        }
        for (var row = 1; row < native.Length; row += 22)
            for (var sample = row + 1; sample < row + 22; sample += 7)
            {
                var point = new Point3d(native[sample], native[sample + 1], native[sample + 2]);
                var uv = new Point2d(native[sample + 3], native[sample + 4]);
                var st = new Point2d(native[sample + 5], native[sample + 6]);
                await Assert.That(curves.Any(curve => CoversNativeWitness(curve, point, uv, st))).IsTrue();
            }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_union_both_visit_assignments_without_an_internal_boundary(bool swapAxes)
    {
        var surface = RetracedRibbon(projective: false);
        var narrow = new Bounds2d(0, .25, 1, .75);
        if (swapAxes)
        {
            surface = surface.SwapUV();
            narrow = narrow.Transpose();
        }

        var hit = surface.IntersectSelf(firstDomain: narrow, secondDomain: Full);

        await Assert.That(hit.Overlaps.Length).IsEqualTo(2);
        await Assert.That(hit.Points.Length + hit.Junctions.Length).IsEqualTo(0);
        var cells = hit.Overlaps.ToArray();
        var area = cells.Sum(cell => cell.FirstDomain.Width * cell.FirstDomain.Height * 16);
        await Assert.That(area).IsEqualTo(2.5).Within(1e-12);
        foreach (var section in hit.Curves.ToArray())
        {
            await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.CoincidentBoundary);
            await CheckRetracedLifts(surface, section, narrow, Full);
            for (var i = 0; i <= 4; i++)
            {
                var curve = section.Curve;
                var p = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, i / 4d));
                await Assert.That(Math.Min(Math.Min(Math.Abs(p.X), Math.Abs(p.X - 2)),
                    Math.Min(Math.Abs(p.Z - .75), Math.Abs(p.Z - 2)))).IsLessThanOrEqualTo(Tolerance);
            }
        }
        foreach (var point in new[] { new Point3d(1, 0, .75), new Point3d(1, 0, 2), new Point3d(0, 0, 1.75), new Point3d(2, 0, 1) })
            await Assert.That(hit.Curves.ToArray().Any(curve => curve.Curve.DropPoint(point).Solution is { } drop &&
                drop.Distance <= Tolerance)).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_reduce_a_retrace_to_a_generator_or_point_when_profile_windows_only_touch(bool axialTouch)
    {
        var surface = RetracedRibbon(projective: false);
        var first = new Bounds2d(0, 0, .125, axialTouch ? .375 : 1);
        var second = new Bounds2d(.875, 0, 1, 1);

        var hit = surface.IntersectSelf(firstDomain: first, secondDomain: second);

        await Assert.That(hit.Overlaps.Length + hit.Junctions.Length).IsEqualTo(0);
        await Assert.That(hit.Curves.Length).IsEqualTo(axialTouch ? 0 : 1);
        await Assert.That(hit.Points.Length).IsEqualTo(axialTouch ? 1 : 0);
        if (axialTouch)
        {
            await Assert.That(hit.Points[0].Point.OffsetFrom(new(1, 0, .75)).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(hit.Points[0].FirstParameters).IsEqualTo(new Point2d(.125, .375));
            await Assert.That(hit.Points[0].SecondParameters).IsEqualTo(new Point2d(.875, 0));
        }
        else
        {
            var section = hit.Curves[0];
            await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.Tangent);
            await CheckRetracedLifts(surface, section, first, second);
            await Assert.That(section.Curve.DropPoint(new(1, 0, 1.5)).Solution!.Value.Distance).IsLessThanOrEqualTo(Tolerance);
        }
    }

    [Test]
    public async Task Should_absorb_a_tangent_edge_already_covered_by_the_opposite_visit_assignment()
    {
        var surface = RetracedRibbon(projective: false);
        var first = new Bounds2d(0, .25, 1, .75);
        var second = new Bounds2d(0, .375, 1, 1);

        var hit = surface.IntersectSelf(firstDomain: first, secondDomain: second);

        await Assert.That(hit.Overlaps.Length).IsEqualTo(1);
        await Assert.That(hit.Overlaps[0].FirstDomain.Min.X).IsEqualTo(.75);
        await Assert.That(hit.Overlaps[0].SecondDomain.Min.X).IsEqualTo(0d);
        await Assert.That(hit.Curves.Length).IsEqualTo(4);
        foreach (var curve in hit.Curves.ToArray())
        {
            await Assert.That(curve.Kind).IsEqualTo(SplineSectionKind.CoincidentBoundary);
            await CheckRetracedLifts(surface, curve, first, second);
        }
    }

    private static bool CoversNativeWitness(SplineSurfaceIntersectionCurve section, Point3d point, Point2d uv, Point2d st)
    {
        if (section.Curve.DropPoint(point).Solution is not { } drop || drop.Distance > 2 * Tolerance)
            return false;
        var first = section.FirstParameters.Evaluate(drop.Parameters.Min);
        var second = section.SecondParameters.Evaluate(drop.Parameters.Min);
        return uv.DistanceTo(new(first.X, first.Y)) <= 2 * Tolerance && st.DistanceTo(new(second.X, second.Y)) <= 2 * Tolerance;
    }

    private static async Task CheckRetracedLifts(BSplineSurface surface, SplineSurfaceIntersectionCurve section,
        Bounds2d first, Bounds2d second)
    {
        for (var i = 0; i <= 12; i++)
        {
            var curve = section.Curve;
            var t = double.Lerp(curve.DomainStart, curve.DomainEnd, i / 12d);
            var point = curve.Evaluate(t);
            var a = section.FirstParameters.Evaluate(t);
            var b = section.SecondParameters.Evaluate(t);
            await Assert.That(first.Contains(new(a.X, a.Y), 1e-12)).IsTrue();
            await Assert.That(second.Contains(new(b.X, b.Y), 1e-12)).IsTrue();
            await Assert.That(point.OffsetFrom(surface.Evaluate(a.X, a.Y)).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(point.OffsetFrom(surface.Evaluate(b.X, b.Y)).Length).IsLessThanOrEqualTo(Tolerance);
        }
    }

    private static BSplineSurface RetracedRibbon(bool projective)
    {
        double[] x = projective ? [0, 2, 2, 3, 2, 0] : [0, 2, 2, 0, 0, 2];
        double[] y = [0, 0, 1, 1, 0, 0];
        var points = new Point3d[12];
        for (var i = 0; i < x.Length; i++)
        {
            var z = i < 2 ? 0 : .75;
            points[2 * i] = new(x[i], y[i], z);
            points[2 * i + 1] = new(x[i], y[i], z + 2);
        }
        return new(1, 1, points, [0, 0, .25, .375, .5, .75, 1, 1], [0, 0, 1, 1],
            projective ? [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2] : []);
    }
}
