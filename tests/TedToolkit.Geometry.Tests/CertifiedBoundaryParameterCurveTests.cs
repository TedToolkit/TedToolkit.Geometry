namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedBoundaryParameterCurveTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_nonuniform_edge_pace_in_both_directions(bool reversed)
    {
        var surface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        Point3d Map(double y) => new(0, reversed ? 1 - y : y, 0);
        var edge = new BSplineCurve(2, [Map(0), Map(.1), Map(1)], [0, 0, 0, 1, 1, 1]);
        const double tolerance = 1e-4;
        var certified = SurfaceParameterCurves.TryCertifyBoundaryParameterCurve(surface, SurfaceBoundarySides.MinimumU,
            edge, new(0, 1), tolerance, out var candidate, reversed);
        await Assert.That(certified).IsTrue();
        var trim = candidate!;
        await Assert.That(trim.MaximumGap).IsLessThanOrEqualTo(tolerance);
        await Assert.That(trim.Parameters.ControlPoints.Length).IsGreaterThan(2);
        for (var i = 0; i <= 32; i++)
        {
            var t = i / 32d;
            var uv = trim.Parameters.Evaluate(t);
            await Assert.That(uv.X).IsEqualTo(0);
            var actual = surface.Evaluate(uv.X, uv.Y);
            await Assert.That(actual.OffsetFrom(Map(.2 * t + .8 * t * t)).Length)
                .IsLessThanOrEqualTo(trim.MaximumGap + 1e-13);
        }
        var fitted = SurfaceParameterCurves.TryFit(surface, new(edge, new(0, 1)), out var ordinary, tolerance);
        await Assert.That(fitted).IsTrue();
        await Assert.That(((BSplineCurve2d)ordinary!).Degree).IsEqualTo(1);
    }

    [Test]
    public async Task Should_break_the_map_at_an_iso_knot_and_refuse_an_edge_leaving_the_side()
    {
        var surface = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, .6, 0), new(0, 1, 0), new(1, 0, 0), new(1, .6, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, .4, 1, 1]);
        var line = new BSplineCurve(1, [new(0, 0, 0), new(0, 1, 0)], [0, 0, 1, 1]);
        var certified = SurfaceParameterCurves.TryCertifyBoundaryParameterCurve(surface, SurfaceBoundarySides.MinimumU,
            line, new(0, 1), 1e-9, out var candidate);
        await Assert.That(certified).IsTrue();
        var trim = candidate!;
        var knotValues = trim.Parameters.Knots.ToArray();
        await Assert.That(knotValues.Any(knot => Math.Abs(knot - .6) <= 1e-12)).IsTrue();
        await Assert.That(trim.Parameters.Evaluate(.6).Y).IsEqualTo(.4).Within(1e-12);

        var lifted = new BSplineCurve(2, [new(0, 0, 0), new(0, .5, .01), new(0, 1, 0)], [0, 0, 0, 1, 1, 1]);
        var accepted = SurfaceParameterCurves.TryCertifyBoundaryParameterCurve(surface, SurfaceBoundarySides.MinimumU,
            lifted, new(0, 1), 1e-4, out var refused);
        await Assert.That(accepted).IsFalse();
        await Assert.That(refused).IsNull();
    }

    [Test]
    [Arguments(false, 0d)]
    [Arguments(true, 0d)]
    [Arguments(false, 8e-5)]
    public async Task Certifies_a_stationary_span_without_affine_edge_pace(bool reversed, double middleControlHeight)
    {
        var (surface, edge) = StationaryBoundaryEdge(reversed, middleControlHeight);
        const double tolerance = 1e-4;
        var accepted = SurfaceParameterCurves.TryCertifyBoundaryParameterCurve(surface, SurfaceBoundarySides.MinimumU,
            edge, new(0, 1), tolerance, out var candidate, reversed);

        await Assert.That(accepted).IsTrue();
        var trim = candidate!;
        await Assert.That(trim.MaximumGap).IsLessThanOrEqualTo(tolerance);
        await Assert.That(trim.Parameters.Evaluate(0).Y).IsEqualTo(reversed ? 1d : 0d);
        await Assert.That(trim.Parameters.Evaluate(1).Y).IsEqualTo(reversed ? 0d : 1d);
        await Assert.That(trim.Parameters.Evaluate(.375)).IsEqualTo(new Point2d(0, .5));
        await Assert.That(trim.Parameters.Evaluate(.625)).IsEqualTo(new Point2d(0, .5));
        var atMiddle = trim.Parameters.Evaluate(.5);
        var measured = edge.Evaluate(.5).OffsetFrom(surface.Evaluate(atMiddle.X, atMiddle.Y)).Length;
        await Assert.That(measured).IsEqualTo(middleControlHeight / 2).Within(1e-15);
        await Assert.That(measured).IsLessThanOrEqualTo(trim.MaximumGap);

        var fitted = SurfaceParameterCurves.TryFit(surface, new(edge, new(0, 1)), out var ordinary, tolerance);
        await Assert.That(fitted).IsTrue();
        await Assert.That(ordinary!.Evaluate(.625)).IsEqualTo(new Point2d(0, .5));
    }

    [Test]
    public async Task Rejects_a_stationary_span_whose_interior_leaves_the_tolerance_band()
    {
        var (surface, edge) = StationaryBoundaryEdge(false, 4e-4);
        const double tolerance = 1e-4;
        var accepted = SurfaceParameterCurves.TryCertifyBoundaryParameterCurve(surface, SurfaceBoundarySides.MinimumU,
            edge, new(0, 1), tolerance, out var candidate);

        await Assert.That(edge.Evaluate(.25)).IsEqualTo(new Point3d(0, .5, 0));
        await Assert.That(edge.Evaluate(.75)).IsEqualTo(new Point3d(0, .5, 0));
        await Assert.That(edge.Evaluate(.5).Z).IsEqualTo(2e-4).Within(1e-15);
        await Assert.That(accepted).IsFalse();
        await Assert.That(candidate).IsNull();
    }

    private static (BSplineSurface Surface, BSplineCurve Edge) StationaryBoundaryEdge(bool reversed, double height)
    {
        var surface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        Point3d Map(double y, double z = 0) => new(0, reversed ? 1 - y : y, z);
        var edge = new BSplineCurve(2, [Map(0), Map(.25), Map(.5), Map(.5, height), Map(.5), Map(.75), Map(1)],
            [0, 0, 0, .25, .25, .75, .75, 1, 1, 1]);
        return (surface, edge);
    }
}
