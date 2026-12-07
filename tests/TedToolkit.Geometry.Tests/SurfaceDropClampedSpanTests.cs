namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceDropClampedSpanTests
{
    private const double Tolerance = 1e-5;
    private const double Width = 4.2e-8;
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    public async Task Should_recognize_a_short_outside_span_that_clamps_to_one_point()
    {
        Point3d[] polygon = [new(.25, -Width / 2, 0), new(.25, -Width / 3, 0), new(.25, -Width / 6, 0), new(.25, 0, 0)];
        var interval = new ParameterInterval(.5 - Width, .5);
        var shortSource = new LineSegment3d(default, new(1e-6, 0, 0)).ToBSplineCurve();
        var longSource = new LineSegment3d(default, new(1e3, 0, 0)).ToBSplineCurve();
        var axes = new Vector2d(1e-9, 1e-9);

        await Assert.That(SurfaceDropClampedSpan.IsSliver(polygon, Unit, axes, shortSource, interval, Tolerance, atPole: false)).IsTrue();
        await Assert.That(SurfaceDropClampedSpan.IsSliver(polygon, Unit, axes, longSource, interval, Tolerance, atPole: false)).IsFalse();
        await Assert.That(SurfaceDropClampedSpan.IsSliver(polygon, Unit, axes, shortSource, interval, Tolerance, atPole: true)).IsFalse();
        polygon[0] = new(.1, -Width / 2, 0);
        await Assert.That(SurfaceDropClampedSpan.IsSliver(polygon, Unit, axes, shortSource, interval, Tolerance, atPole: false)).IsFalse();
    }

    [Test]
    public async Task Should_keep_a_short_in_domain_span()
    {
        Point3d[] polygon = [new(.25, 0, 0), new(.25, Width / 6, 0), new(.25, Width / 3, 0), new(.25, Width / 2, 0)];
        var source = new LineSegment3d(default, new(1e-6, 0, 0)).ToBSplineCurve();
        var accepted = SurfaceDropClampedSpan.IsSliver(polygon, Unit, new(1e-9, 1e-9), source,
            new(.5 - Width, .5), Tolerance, atPole: false);

        await Assert.That(accepted).IsFalse();
    }

    [Test]
    public async Task Should_stretch_the_same_polygon_only_where_the_lift_stays_within_tolerance()
    {
        var surface = Plane();
        var range = new ParameterInterval(.5, .75);
        var expanded = new ParameterInterval(.5 - Width, .75);
        var source = LineAt(1e-7);
        var controls = Enumerable.Range(0, 4).Select(i =>
        {
            var point = source.Evaluate(range.Evaluate(i / 3d));
            return new Point3d(point.X, point.Y, 0);
        }).ToArray();
        var stretched = SurfaceDropClampedSpan.TryStretch(controls, range, expanded, source, surface, Unit, Tolerance, default);

        await Assert.That(stretched).IsNotNull();
        await Assert.That(stretched!.DomainStart).IsEqualTo(expanded.Min);
        await Assert.That(stretched.DomainEnd).IsEqualTo(expanded.Max);
        await Assert.That(stretched.ControlPoints.SequenceEqual(controls)).IsTrue();
        await Assert.That(SurfaceDropClampedSpan.TryStretch(controls, range, new(.4, .75), source, surface, Unit, Tolerance, default)).IsNull();
        await Assert.That(SurfaceDropClampedSpan.TryStretch(controls, range, expanded, LineAt(.002), surface, Unit, Tolerance, default)).IsNull();
        await Assert.That(SurfaceDropClampedSpan.TryStretch(controls, range, new(.4, .8), source, surface, Unit, Tolerance, default)).IsNull();
        controls[1] = new(-.1, .1, 0);
        await Assert.That(SurfaceDropClampedSpan.TryStretch(controls, range, expanded, source, surface, Unit, Tolerance, default)).IsNull();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_absorb_a_boundary_sliver_in_the_full_interval_drop(bool reverse)
    {
        const double scale = 1d / (1 << 29);
        // The transverse velocity vanishes at the three interior probe stations.
        var source = new BSplineCurve(4,
            [new(.25, -10 * scale, 0), new(.25, -11.125 * scale, 0), new(.25, -9.5 * scale, 0),
                new(.25, -11.125 * scale, 0), new(.25 + 1d / 4096, -10 * scale, 0)],
            [0, 0, 0, 0, 0, 1, 1, 1, 1, 1]);
        if (reverse)
            source = source.Reverse();
        var surface = Plane();
        var drops = surface.DropCurve(source, Tolerance);

        await Assert.That(drops.Length).IsEqualTo(1);
        var trace = drops[0].Trace;
        await Assert.That(trace.DomainStart).IsEqualTo(0);
        await Assert.That(trace.DomainEnd).IsEqualTo(1);
        await Assert.That(trace.ParameterCurve.Knots.Contains(reverse ? .75 : .25)).IsFalse();
        await Assert.That(trace.ParameterCurve.Knots.Contains(.5)).IsTrue();
        await Assert.That(source.TryBoundLiftGap(trace.ParameterCurve, surface, out var gap, sufficientBound: Tolerance)).IsTrue();
        await Assert.That(gap).IsLessThanOrEqualTo(Tolerance);
    }

    [Test]
    public async Task Should_keep_the_projected_cuts_when_an_adjacent_polygon_needs_a_boundary_repair()
    {
        const double cut = 1e-7;
        var source = new BSplineCurve(2,
            [new(.25, -2e-8, 0), new(.25, -1e-8, 0), new(.25, 0, 0), new(.45, 0, 0), new(.65, .4, 0)],
            [0, 0, 0, cut, cut, 1, 1, 1]);
        var surface = Plane();
        var drops = surface.DropCurve(source, Tolerance);

        await Assert.That(drops.Length).IsEqualTo(1);
        await Assert.That(drops[0].Trace.ParameterCurve.Knots.Contains(cut / 4)).IsTrue();
        await Assert.That(drops[0].Trace.ParameterCurve.Knots.Contains(cut)).IsTrue();
    }

    private static BSplineCurve LineAt(double height) => new LineSegment3d(new(.25, .1, height), new(.4, .2, height)).ToBSplineCurve();

    private static BSplineSurface Plane() => new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(Unit);
}
