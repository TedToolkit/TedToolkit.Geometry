namespace TedToolkit.Geometry.Tests;

internal sealed class AffineSplinePlaneCoincidenceTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_the_native_plane_and_its_own_bilinear_form(bool changedClock)
    {
        // fixtures/surface.plane_p1/pin101_coincidence.json and plane/p1.rs::coincidence_of_planes.
        var plane = new PlanarSurface3d(new(1, 2, 3), new(2, 0, 0), new(0, 3, 0));
        Point3d[] controls = [new(1, 2, 3), new(1, 5, 3), new(3, 2, 3), new(3, 5, 3)];
        var spline = changedClock
            ? new BSplineSurface(1, 1, controls, [2, 2, 3, 3], [-3, -3, -2, -2], [2, 2, 2, 2])
            : CreatePatch(controls);

        var checkedPeer = SurfaceIntersections.TryCheckWholePlanePatchCoincidence(plane, Unit, spline, 1e-6, out var result);
        await Assert.That(checkedPeer).IsTrue();
        await Assert.That(result).IsEqualTo(new PlanePatchCoincidence(true, 0));
    }

    [Test]
    public async Task Should_check_spline_corners_under_the_whole_branch_without_the_analytic_angle_gate()
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var rise = Math.ScaleB(1, -16);
        var tolerance = rise * 1.125;
        var second = CreatePatch([default, new(0, 1, 0), new(1, 0, rise), new(1, 1, rise)]);
        var sameChartAsPlane = new PlanarSurface3d(default, new(1, 0, rise), new(0, 1, 0));

        await Assert.That(SurfaceIntersections.TryCheckWholePlanePatchCoincidence(first, Unit, second, tolerance, out var result)).IsTrue();
        await Assert.That(result).IsEqualTo(new PlanePatchCoincidence(true, rise));
        await Assert.That(SurfaceIntersections.CheckPlanePatchCoincidence(first, Unit, sameChartAsPlane, Unit, tolerance, wholeSurface: true))
            .IsEqualTo(new PlanePatchCoincidence(false, -1));
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_check_a_convex_planar_trapezoid_in_polynomial_and_rational_charts(bool rational, bool reverse)
    {
        // Perturb one corner of the pin101 planar peer in its plane by an exact dyadic distance.
        var plane = new PlanarSurface3d(new(1, 2, 3), new(2, 0, 0), new(0, 3, 0));
        var displacement = Math.ScaleB(1, -20);
        var spline = new BSplineSurface(1, 1,
            [new(1, 2, 3), new(1, 5, 3), new(3, 2, 3), new(3 + displacement, 5, 3)],
            [0, 0, 1, 1], [0, 0, 1, 1], rational ? [1, 2, 3, 4] : []);
        if (reverse)
            spline = spline.ReverseU();

        await Assert.That(SurfaceIntersections.TryCheckWholePlanePatchCoincidence(plane, Unit, spline, 1e-6, out var accepted)).IsTrue();
        await Assert.That(accepted).IsEqualTo(new PlanePatchCoincidence(true, displacement));
        await Assert.That(SurfaceIntersections.TryCheckWholePlanePatchCoincidence(plane, Unit, spline,
            double.BitDecrement(displacement), out var missed)).IsTrue();
        await Assert.That(missed).IsEqualTo(new PlanePatchCoincidence(false, -1));
    }

    [Test]
    public async Task Should_distinguish_a_failed_comparison_from_an_unproved_planar_bilinear_chart()
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var offset = CreatePatch([new(0, 0, 1), new(0, 1, 1), new(1, 0, 1), new(1, 1, 1)]);
        var same = first.CreatePatch(Unit);
        var warped = CreatePatch([default, new(0, 1, 0), new(1, 0, 0), new(1, 1, .01)]);
        var concave = CreatePatch([default, new(0, 1, 0), new(1, 0, 0), new(.25, .25, 0)]);
        var folded = CreatePatch([default, new(1, 1, 0), new(1, 0, 0), new(0, 1, 0)]);
        var dependent = CreatePatch([default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0)]);
        var weighted = new BSplineSurface(1, 1, same.ControlPoints, same.KnotsU, same.KnotsV, [1, 1, 1, 2]);
        var large = Math.ScaleB(1, 54);
        var roundedTwist = CreatePatch([new(1, 0, 0), new(0, 1, 0), new(large, 0, 0), new(large, 1, 0)]);

        await Assert.That(SurfaceIntersections.TryCheckWholePlanePatchCoincidence(first, Unit, offset, .1, out var missed)).IsTrue();
        await Assert.That(missed).IsEqualTo(new PlanePatchCoincidence(false, -1));
        await Assert.That(SurfaceIntersections.TryCheckWholePlanePatchCoincidence(first, Unit, same, 0, out var zero)).IsTrue();
        await Assert.That(zero).IsEqualTo(new PlanePatchCoincidence(false, -1));
        await Assert.That(SurfaceIntersections.TryCheckWholePlanePatchCoincidence(first, Unit, weighted, 1e-6, out var rational)).IsTrue();
        await Assert.That(rational).IsEqualTo(new PlanePatchCoincidence(true, 0));

        foreach (var unsupported in new[] { warped, concave, folded, dependent, roundedTwist })
        {
            var supported = SurfaceIntersections.TryCheckWholePlanePatchCoincidence(first, Unit, unsupported, 10, out var diagnostic);
            await Assert.That(supported).IsFalse();
            await Assert.That(diagnostic).IsEqualTo(new PlanePatchCoincidence(false, -1));
        }
    }

    private static BSplineSurface CreatePatch(ReadOnlySpan<Point3d> controls) => new(1, 1, controls, [0, 0, 1, 1], [0, 0, 1, 1]);
}
