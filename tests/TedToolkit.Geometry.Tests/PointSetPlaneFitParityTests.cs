using TedToolkit.Geometry;

namespace TedToolkit.Geometry.Tests;

internal sealed class PointSetPlaneFitParityTests
{
    // SolidCore geom/geom_utility/p2.rs::issue_33608_best_fit_plane_counts_points_below_plane.
    [Test]
    [Arguments(false, -1d)]
    [Arguments(false, 1d)]
    [Arguments(true, -1d)]
    [Arguments(true, 1d)]
    public async Task Should_measure_the_absolute_plane_residual_on_both_sides(bool tilted, double sign)
    {
        var origin = tilted ? new Point3d(10, -5, 3) : new Point3d(2, 2, 0);
        var normal = tilted ? new Vector3d(2d / 3, -1d / 3, 2d / 3) : new Vector3d(0, 0, 1);
        var first = tilted ? new Vector3d(2d / 3, 2d / 3, -1d / 3) : new Vector3d(1, 0, 0);
        var second = normal.Cross(first);
        var points = new Point3d[26];

        var index = 0;
        for (var i = -2; i <= 2; i++)
        for (var j = -2; j <= 2; j++)
            points[index++] = origin.Along(first, i).Along(second, j);
        points[index] = origin.Along(normal, sign);

        // The symmetric scatter has the fitted normal +/-n and centroid one twenty-sixth
        // of the way toward the outlier, so the exact maximum residual is 25/26 model units.
        const double expected = 25d / 26;
        await Assert.That(PointSetFitting.TryFitPlane(points, .5, out var tight)).IsTrue();
        await Assert.That(tight.Kind).IsEqualTo(PointSetKind.Scattered);
        await Assert.That(tight.MaximumResidual).IsEqualTo(expected).Within(1e-12);

        await Assert.That(PointSetFitting.TryFitPlane(points, 1, out var loose)).IsTrue();
        await Assert.That(loose.Kind).IsEqualTo(PointSetKind.Planar);
        await Assert.That(loose.MaximumResidual).IsEqualTo(expected).Within(1e-12);
        await Assert.That(loose.Centroid.OffsetFrom(origin.Along(normal, sign / 26)).Length).IsLessThanOrEqualTo(1e-12);
    }
}
