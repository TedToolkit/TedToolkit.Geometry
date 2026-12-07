// Adapts the near-closure and rational weight regressions in SolidCore's solidcore-step/src/topology_tests.rs.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class ClosureRepairTests
{
    private const double Tolerance = .001;
    private const double Gap = .00001;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_a_clamped_end_pair_at_its_mean(bool transpose)
    {
        var authored = Tube(Gap);
        if (transpose)
            authored = authored.SwapUV();
        var repaired = authored.RepairPeriodicBoundary(Tolerance);
        var periodic = new PeriodicSplineSurface3d(repaired);
        await Assert.That(periodic.IsPeriodicU).IsEqualTo(!transpose);
        await Assert.That(periodic.IsPeriodicV).IsEqualTo(transpose);
        var comparable = transpose ? repaired.SwapUV() : repaired;
        await Assert.That(comparable.ControlPoints[0]).IsEqualTo(new Point3d(Gap / 2, 0, 0));
        await Assert.That(comparable.ControlPoints[1]).IsEqualTo(new Point3d(Gap / 2, 0, 5));
        await Assert.That(comparable.ControlPoints[..2].ToArray()).IsEquivalentTo(comparable.ControlPoints[^2..].ToArray());
        await Assert.That(comparable.ControlPoints[2..^2].ToArray()).IsEquivalentTo(Tube(Gap).ControlPoints[2..^2].ToArray());
        await Assert.That(MaximumChange(authored, repaired)).IsLessThanOrEqualTo(Gap / 2 + 1e-15);
    }

    [Test]
    [Arguments(0d)]
    [Arguments(1e6)]
    public async Task Should_include_rational_weight_drift_in_the_displacement_bound(double offset)
    {
        // The source net fits a 10 x 10 x 5 box. Its least weight is one.
        var bound = (2 * Tolerance - Gap) / 15;
        var inside = Tube(Gap, offset, 1 + .99 * bound);
        var outside = Tube(Gap, offset, 1 + 1.01 * bound);
        var joined = inside.RepairPeriodicBoundary(Tolerance);
        await Assert.That(new PeriodicSplineSurface3d(joined).IsPeriodicU).IsTrue();
        await Assert.That(joined.ControlPoints[0]).IsEqualTo(joined.ControlPoints[^2]);
        await Assert.That(joined.Weights[0]).IsEqualTo((inside.Weights[0] + inside.Weights[^2]) / 2);
        await Assert.That(joined.Weights[0]).IsEqualTo(joined.Weights[^2]);
        await Assert.That(MaximumChange(inside, joined)).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(ReferenceEquals(outside.RepairPeriodicBoundary(Tolerance), outside)).IsTrue();
    }

    [Test]
    public async Task Should_keep_existing_periodicity_and_refuse_unsafe_end_pair_repairs()
    {
        var candidate = Tube(Gap);
        var unclamped = BSplineSurface.CreateUnclamped(1, 1, candidate.ControlPoints, [-1, 0, 1, 2, 3, 4, 5], candidate.KnotsV);
        var doubleWrap = new Point3d[9];
        for (var u = 0; u < 3; u++)
        for (var v = 0; v < 3; v++)
            doubleWrap[3 * u + v] = new(u == 1 ? 10 : u * Gap, v == 1 ? 10 : v * Gap, 0);
        var ambiguous = new BSplineSurface(1, 1, doubleWrap, [0, 0, 1, 2, 2], [0, 0, 1, 2, 2]);

        foreach (var spline in new[] { Tube(0), Tube(1e-11), Tube(.01), Tube(Gap, endWeight: 2), Tube(Gap, width: .005), unclamped, ambiguous })
            await Assert.That(ReferenceEquals(spline.RepairPeriodicBoundary(Tolerance), spline)).IsTrue();
    }

    private static BSplineSurface Tube(double gap, double offset = 0, double? endWeight = null, double width = 10)
    {
        var ring = new[] { new Point2d(0, 0), new(width, 0), new(width, width), new(0, width), new(gap, 0) };
        var points = ring.SelectMany(point => new[] { new Point3d(offset + point.X, offset + point.Y, 0),
            new Point3d(offset + point.X, offset + point.Y, 5) }).ToArray();
        double[] weights = endWeight is { } last ? [1, 1, 1, 1, 1, 1, 1, 1, last, last] : [];
        return new(1, 1, points, [0, 0, 1, 2, 3, 4, 4], [0, 0, 1, 1], weights);
    }

    private static double MaximumChange(BSplineSurface before, BSplineSurface after)
    {
        var worst = 0d;
        for (var i = 0; i <= 40; i++)
        for (var j = 0; j <= 8; j++)
        {
            var u = double.Lerp(before.DomainU.Start, before.DomainU.End, i / 40d);
            var v = double.Lerp(before.DomainV.Start, before.DomainV.End, j / 8d);
            worst = Math.Max(worst, before.Evaluate(u, v).OffsetFrom(after.Evaluate(u, v)).Length);
        }
        return worst;
    }
}
