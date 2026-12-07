namespace TedToolkit.Geometry.Tests;

internal sealed class SsiInversePlacementTests
{
    /// <summary>Verifies that an exact point witness survives a singular inverse and that an off-chart point is refused.</summary>
    [Test]
    public async Task Should_use_a_reproducing_bounded_witness_when_the_inverse_is_singular()
    {
        var patch = TryGetClosestPointTests.PointChart();
        var point = new Point3d(1, -2, .5);
        await Assert.That(patch.TryPlacePoint(point, out var uv, new(.37, .27))).IsTrue();
        await Assert.That(patch.Surface.ActiveSurfaceBounds.Contains(uv)).IsTrue();
        await Assert.That(patch.Surface.Evaluate(uv.X, uv.Y)).IsEqualTo(point);
        await Assert.That(patch.TryPlacePoint(new(1.0001, -2, .5), out _)).IsFalse();
    }

    /// <summary>Verifies that a constrained foot seeds the curved continuation and that its UV is not a substitute for inversion.</summary>
    [Test]
    public async Task Should_recover_the_end_cell_continuation_of_a_rational_chart()
    {
        var patch = TryGetClosestPointTests.Cylinder();
        var angle = 185 * (Math.PI / 180);
        var target = new Point3d(1.4 * Math.Cos(angle), 1.4 * Math.Sin(angle), .88);
        var bounds = patch.Surface.ActiveSurfaceBounds;
        await Assert.That(patch.TryGetClosestPoint(target, out var closest)).IsTrue();
        await Assert.That(closest.SurfacePoint.Parameters.X).IsEqualTo(bounds.Max.X);
        await Assert.That(closest.SurfacePoint.Distance).IsGreaterThan(.1);
        await Assert.That(patch.TryPlacePoint(target, out var uv)).IsTrue();
        await Assert.That(uv.X).IsGreaterThan(bounds.Max.X);
        var continued = patch.Surface.EvaluateForTrim(uv).Point;
        await Assert.That(continued.OffsetFrom(target).Length).IsLessThanOrEqualTo(8e-10);
        await Assert.That(patch.TryPlacePoint(new(target.X * 1.001, target.Y * 1.001, target.Z), out _)).IsFalse();
    }
}
