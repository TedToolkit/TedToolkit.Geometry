using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CurveSurfaceBandProofTests
{
    [Test]
    public async Task Should_certify_only_the_positive_weight_spline_interval_that_clears_the_plane()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 1), new(0, 1, 1));
        var spline = new BSplineCurve(1, [new(0, 0, 2), new(0, 0, -2)], [0, 0, 1, 1], [1, 2]);
        await Assert.That(spline.ProvesClearOfSurfaceBand(new(0, .15), plane, .25)).IsTrue();
        await Assert.That(spline.ProvesClearOfSurfaceBand(new(0, 1), plane, .25)).IsFalse();
        await Assert.That(spline.ProvesClearOfSurfaceBand(new(.15, 0), plane, .25)).IsTrue();
        await Assert.That(spline.ProvesClearOfSurfaceBand(new(-.15, 0), plane, .25)).IsFalse();
        await Assert.That(new Point3d(0, 0, 1).ProvesClearOfSurfaceBand(plane, .5)).IsTrue();
        await Assert.That(new Point3d(0, 0, 1).ProvesClearOfSurfaceBand(plane, .6)).IsFalse();
    }

    [Test]
    public async Task Should_use_the_complete_ellipse_against_a_plane_and_either_side_of_a_radial_band()
    {
        var sphere = new SphereSurface3d(default, 4);
        var cylinder = new CylinderSurface3d(default, 4);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var raised = new Ellipse3d(XyFrame(new(0, 0, 6)), 2, 1);
        var offAxis = new Circle3d(XyFrame(new(7, 0, 20)), 1);
        var on = new Circle3d(default, 4);
        var crossing = new Circle3d(XyFrame(new(4, 0, 0)), 1);
        ParameterInterval turn = new(0, Math.Tau);
        await Assert.That(raised.ProvesClearOfSurfaceBand(turn, plane, 1)).IsTrue();
        await Assert.That(raised.ProvesClearOfSurfaceBand(turn, sphere, 1)).IsTrue();
        await Assert.That(raised.ProvesClearOfSurfaceBand(turn, cylinder, 1)).IsTrue();
        await Assert.That(offAxis.ProvesClearOfSurfaceBand(turn, cylinder, 1)).IsTrue();
        await Assert.That(on.ProvesClearOfSurfaceBand(turn, sphere, 0)).IsFalse();
        await Assert.That(on.ProvesClearOfSurfaceBand(turn, cylinder, 0)).IsFalse();
        await Assert.That(crossing.ProvesClearOfSurfaceBand(turn, cylinder, 0)).IsFalse();
        await Assert.That(new Point3d(0, 0, 100).ProvesClearOfSurfaceBand(cylinder, 3)).IsTrue();
    }

    [Test]
    public async Task Should_preserve_the_rounding_band_and_abstain_when_a_native_support_is_unknown()
    {
        const double elevation = 1e15;
        var plane = new PlanarSurface3d(new(0, 0, elevation), new(1, 0, 0), new(0, 1, 0));
        await Assert.That(new Point3d(0, 0, Math.BitIncrement(elevation)).ProvesClearOfSurfaceBand(plane, 0)).IsFalse();
        await Assert.That(new Point3d(0, 0, elevation + 100).ProvesClearOfSurfaceBand(plane, 0)).IsTrue();
        await Assert.That(new Point3d(0, 0, elevation + 100).ProvesClearOfSurfaceBand(plane, double.NaN)).IsFalse();
        var unsupported = new ConeSurface3d(default, 4, .1);
        await Assert.That(new Point3d(0, 0, 100).ProvesClearOfSurfaceBand(unsupported, 0)).IsFalse();
        var singular = new HomogeneousBSplineCurve(1, [new(new(0, 0, 2), 1), new(new(0, 0, -2), -1)], [0, 0, 1, 1]);
        await Assert.That(singular.ProvesClearOfSurfaceBand(new(0, 1), plane, 0)).IsFalse();
    }

    [Test]
    public async Task Should_prove_nested_and_parallel_conics_clear_in_both_curve_orders()
    {
        ParameterInterval turn = new(0, Math.Tau);
        var outer = new Ellipse3d(default, 6, 5);
        var inner = new Circle3d(XyFrame(new(2, 0, 0)), .5);
        var parallel = new Ellipse3d(XyFrame(new(0, 0, 1)), 6, 5);
        await Assert.That(outer.ProvesSeparationFrom(turn, inner, turn, 2.4)).IsTrue();
        await Assert.That(inner.ProvesSeparationFrom(turn, outer, turn, 2.4)).IsTrue();
        await Assert.That(outer.ProvesSeparationFrom(turn, inner, turn, 2.5)).IsFalse();
        await Assert.That(outer.ProvesSeparationFrom(turn, parallel, turn, .9)).IsTrue();
        await Assert.That(parallel.ProvesSeparationFrom(turn, outer, turn, 1)).IsFalse();
        await Assert.That(outer.ProvesSeparationFrom(turn, new Point3d(0, 0, 0), 4.9)).IsTrue();
        await Assert.That(outer.ProvesSeparationFrom(turn, new Point3d(6, 0, 0), 0)).IsFalse();
    }

    [Test]
    public async Task Should_project_a_trimmed_positive_weight_hull_to_prove_curve_and_point_separation()
    {
        var ellipse = new Ellipse3d(default, 6, 5);
        var line = new LineSegment3d(new(0, 0, 1), new(0, 0, -1));
        ParameterInterval shortInterval = new(0, .2);
        ParameterInterval turn = new(0, Math.Tau);
        await Assert.That(ellipse.ProvesSeparationFrom(turn, line, shortInterval, .5)).IsTrue();
        await Assert.That(line.ProvesSeparationFrom(shortInterval, ellipse, turn, .5)).IsTrue();
        await Assert.That(ellipse.ProvesSeparationFrom(turn, line, new(0, 1), .5)).IsFalse();

        var spline = new BSplineCurve(2, [default, new(1, 2, 0), new(2, 0, 0)], [0, 0, 0, 1, 1, 1], [1, 3, 1]);
        await Assert.That(spline.ProvesSeparationFrom(new(0, 1), new Point3d(1, 1, 2), 1.9)).IsTrue();
        await Assert.That(spline.ProvesSeparationFrom(new(0, 1), new Point3d(1, 1, 0), 0)).IsFalse();
    }

    [Test]
    public async Task Should_certify_the_same_proofs_for_portable_curves_and_surfaces_after_json_round_trip()
    {
        ParameterInterval turn = new(0, Math.Tau);
        var circle = new CircleRecord(new(0, 0, 2), new(1, 0, 0), new(0, 1, 0), 2);
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        var restoredCircle = JsonSerializer.Deserialize<CurveRecord>(JsonSerializer.Serialize<CurveRecord>(circle))!;
        var restoredPlane = JsonSerializer.Deserialize<SurfaceRecord>(JsonSerializer.Serialize<SurfaceRecord>(plane))!;
        var second = circle with { Center = new(0, 0, 0) };
        await Assert.That(CurveOperations.ProvesClearOfSurfaceBand(restoredCircle, turn, restoredPlane, 1.5)).IsTrue();
        await Assert.That(CurveOperations.ProvesClearOfSurfaceBand(restoredCircle, turn, restoredPlane, 2)).IsFalse();
        await Assert.That(CurveOperations.ProvesClearOfSurfaceBand(new Coordinate3(0, 0, 2), restoredPlane, 1.5)).IsTrue();
        await Assert.That(CurveOperations.ProvesSeparation(restoredCircle, turn, second, turn, 1.5)).IsTrue();
        await Assert.That(CurveOperations.ProvesSeparation(restoredCircle, turn, circle.Center, 1.5)).IsTrue();
    }

    private static Frame3d XyFrame(Point3d origin) =>
        Frame3d.TryCreate(origin, new(1, 0, 0), new(0, 1, 0), out var frame)
            ? frame : throw new InvalidOperationException("The XY frame could not be constructed.");
}
