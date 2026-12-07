namespace TedToolkit.Geometry.Tests;

internal sealed class SplineSilhouetteTraceTests
{
    private const double Tolerance = 1e-6;
    private static readonly PlaneProjection3d Parallel = PlaneProjection3d.Parallel(default, new(1, 2, 3));

    [Test]
    [Arguments(false, "bowl-open")]
    [Arguments(true, "bowl-closed")]
    public async Task Should_match_native_open_and_closed_traces(bool closed, string name)
    {
        var native = await SolidCoreReference.ReadObservations("spline_silhouette_trace", "TEDTOOLKIT_SPLINE_SILHOUETTE_TRACE_REFERENCE");
        var surface = Bowl();
        var view = closed ? PlaneProjection3d.Perspective(default, default, new(.5, .5, .41)) : Parallel;
        var seed = closed ? new Point2d(.798, .5) : new(.502, .5);
        await Assert.That(surface.TryTraceSilhouetteBranch(seed, view, Tolerance, .1, out var result)).IsTrue();
        var branch = result!;
        var start = branch.Parameters.Evaluate(branch.Parameters.DomainStart);
        var end = branch.Parameters.Evaluate(branch.Parameters.DomainEnd);
        if (closed)
        {
            await Assert.That(start).IsEqualTo(end);
            await Assert.That(start.DistanceTo(new(.5, .5))).IsEqualTo(.3).Within(1e-11);
            await Assert.That(start.DistanceTo(seed)).IsLessThan(.003);
        }
        else
        {
            await Assert.That(start.DistanceTo(new(1, .25))).IsLessThan(1e-11);
            await Assert.That(end.DistanceTo(new(0, .75))).IsLessThan(1e-11);
        }
        var curve = (BSplineCurve)branch.Curve;
        var row = native[name];
        await Assert.That(row.Length).IsEqualTo(1 + (int)row[0] * 9 * 8);
        var search = new CurvePointSearchOptions(CurvePointQuery.Closest, SingleResult: true);
        for (var i = 1; i < row.Length; i += 8)
        {
            var point = new Point3d(row[i + 2], row[i + 3], row[i + 4]);
            var lifted = new Point3d(row[i + 5], row[i + 6], row[i + 7]);
            await Assert.That(curve.SolvePoint(point, search).Single().Distance).IsLessThan(2 * Tolerance);
            await Assert.That(curve.SolvePoint(lifted, search).Single().Distance).IsLessThan(2 * Tolerance);
        }
        await CheckPairedFit(surface, branch, closed);
    }

    [Test]
    public async Task Should_cross_a_smooth_knot_and_end_on_the_requested_rectangle()
    {
        var surface = Bowl().InsertKnotU(.4).InsertKnotV(.5);
        var domain = new Bounds2d(.2, .25, .8, .65);
        await Assert.That(surface.TryTraceSilhouetteBranch(new(.5, .5), Parallel, Tolerance, .1, out var result, domain)).IsTrue();
        var branch = result!;
        var start = branch.Parameters.Evaluate(branch.Parameters.DomainStart);
        var end = branch.Parameters.Evaluate(branch.Parameters.DomainEnd);
        await Assert.That(start.DistanceTo(new(.8, .35))).IsLessThan(1e-11);
        await Assert.That(end.DistanceTo(new(.2, .65))).IsLessThan(1e-11);
        await CheckPairedFit(surface, branch, false);
    }

    [Test]
    public async Task Should_report_missing_or_unresolved_regular_branches()
    {
        var surface = Bowl();
        var normal = PlaneProjection3d.Parallel(default, new(0, 0, 1));
        await Assert.That(surface.TryTraceSilhouetteBranch(new(.4, .4), normal, Tolerance, .1, out _)).IsFalse();
        await Assert.That(surface.TryTraceSilhouetteBranch(new(2, .4), Parallel, Tolerance, .1, out _)).IsFalse();
        var crease = surface.InsertKnotU(.4, 2);
        await Assert.That(crease.TryTraceSilhouetteBranch(new(.5, .5), Parallel, Tolerance, .1, out _)).IsFalse();
        await Assert.That(() => surface.TryTraceSilhouetteBranch(new(.5, .5), Parallel, Tolerance, .1, out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_refuse_a_nearly_grazing_view_when_the_local_equation_has_no_root()
    {
        const double height = 1e-14;
        var surface = new BSplineSurface(2, 1,
            [default, new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, height), new(1, 1, height)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var view = PlaneProjection3d.Parallel(default, new(1, 0, -height));
        await Assert.That(surface.TryTraceSilhouetteBranch(new(.5, .5), view, Tolerance, .1, out _)).IsFalse();
    }

    private static async Task CheckPairedFit(BSplineSurface surface, SurfaceSilhouetteSegment branch, bool closed)
    {
        await Assert.That(branch.Curve.DomainStart).IsEqualTo(branch.Parameters.DomainStart);
        await Assert.That(branch.Curve.DomainEnd).IsEqualTo(branch.Parameters.DomainEnd);
        double[] knots = ((BSplineCurve)branch.Curve).Knots.ToArray();
        for (var span = 3; span < knots.Length - 4; span++)
        {
            var lo = knots[span];
            var hi = knots[span + 1];
            if (hi <= lo)
                continue;
            for (var index = 1; index <= 7; index++)
            {
                var t = double.Lerp(lo, hi, index / 8d);
                var uv = branch.Parameters.Evaluate(t);
                var point = surface.Evaluate(uv.X, uv.Y);
                await Assert.That(branch.Curve.Evaluate(t).OffsetFrom(point).Length).IsLessThan(1.25 * Tolerance);
                var equation = closed ? Math.Abs(uv.DistanceTo(new(.5, .5)) - .3) : Math.Abs(uv.X + 2 * uv.Y - 1.5);
                await Assert.That(equation).IsLessThan(1.25 * Tolerance);
            }
        }
    }

    private static BSplineSurface Bowl() => new(2, 2,
        [new(0, 0, 0), new(0, .5, 0), new(0, 1, 1),
         new(.5, 0, 0), new(.5, .5, 0), new(.5, 1, 1),
         new(1, 0, 1), new(1, .5, 1), new(1, 1, 2)],
        [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
}
