using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class NearCoincidentLoftUnionControlsTests
{
    private static readonly SurfaceIntersections.BooleanSplineAffineMap Identity = new(false, false, false);

    /// <summary>Only the fourth chart station separates these continuous sheets.
    /// Moving the pole three rows makes every probe agree, so the exact cells must still decide.</summary>
    [Test]
    public async Task Should_check_the_last_native_knot_probe_and_keep_exact_work_for_a_missed_defect()
    {
        var flat = Sheet(-1);
        var detected = SurfaceIntersections.CertifyBooleanCommonGrid(flat, Sheet(96), singleMap: Identity);
        await Assert.That(detected.Map.HasValue).IsFalse();
        await Assert.That(detected.CornerRejections).IsEqualTo(0);
        await Assert.That(detected.RawPointRejections).IsEqualTo(0);
        await Assert.That(detected.ChartProbeRejections).IsEqualTo(1);
        await Assert.That(detected.WorkSpent).IsEqualTo(0);

        var missed = SurfaceIntersections.CertifyBooleanCommonGrid(flat, Sheet(99), singleMap: Identity);
        await Assert.That(missed.Map.HasValue).IsFalse();
        await Assert.That(missed.RawPointRejections).IsEqualTo(0);
        await Assert.That(missed.ChartProbeRejections).IsEqualTo(0);
        await Assert.That(missed.RestrictionWork).IsGreaterThan(0);

        static BSplineSurface Sheet(int row)
        {
            var poles = new Point3d[257 * 9];
            for (var i = 0; i <= 256; i++)
                for (var j = 0; j <= 8; j++)
                    poles[i * 9 + j] = new(i / 256d, j / 8d, i == row && j == 1 ? 1 : 0);
            return new(1, 1, poles, Knots(256), Knots(8));
        }

        static double[] Knots(int n) => [0, .. Enumerable.Range(0, n + 1).Select(i => i / (double)n), 1];
    }

    /// <summary>A high-degree fit outside the raw-witness degree cap may still contradict the whole-chart map.</summary>
    [Test]
    public async Task Should_refuse_dense_degree_nine_identity_before_exact_decomposition()
    {
        var flat = Sheet(0);
        var ridge = Sheet(1);
        var proof = SurfaceIntersections.CertifyBooleanCommonGrid(flat, ridge, singleMap: Identity);
        await Assert.That(proof.Map.HasValue).IsFalse();
        await Assert.That(proof.CornerRejections).IsEqualTo(0);
        await Assert.That(proof.RawPointRejections).IsEqualTo(0);
        await Assert.That(proof.ChartProbeRejections).IsEqualTo(1);
        await Assert.That(proof.WorkSpent).IsEqualTo(0);

        static BSplineSurface Sheet(double rise)
        {
            var poles = new Point3d[265 * 2];
            for (var i = 0; i < 265; i++)
                for (var j = 0; j < 2; j++)
                    poles[i * 2 + j] = new(i / 264d, j, i is 0 or 264 ? 0 : rise);
            double[] knots = [.. Enumerable.Repeat(0d, 10), .. Enumerable.Range(1, 255).Select(i => i / 256d),
                .. Enumerable.Repeat(1d, 10)];
            return new(9, 1, poles, knots, [0, 0, 1, 1]);
        }
    }

    /// <summary>All four corners coincide. A local gap beyond the joining tolerance defeats the whole-wall shortcut.</summary>
    [Test]
    public async Task Should_defer_a_dense_wall_with_a_local_gap_and_matching_corners()
    {
        var lower = Body(false, 0);
        var upper = Body(true, 0);
        var gapped = Body(true, 1e-5);
        const double zone = 1e-7;
        await Assert.That(Brep.TryPairLoftWalls(lower, upper, zone, default, out _, out _)).IsTrue();
        await Assert.That(Brep.TryPairLoftWalls(lower, gapped, zone, default, out _, out _)).IsFalse();
        await Assert.That(Brep.TryPairLoftWalls(gapped, lower, zone, default, out _, out _)).IsFalse();

        static Brep Body(bool above, double gap)
        {
            ImmutableArray<ICurve3d> Profile(double z)
            {
                var poles = new Point3d[403];
                for (var i = 0; i < poles.Length; i++)
                {
                    var x = 4d * i / 402;
                    var y = .04 * x * (4 - x) * (1 + z / 8);
                    poles[i] = new(x, y + (i == 40 ? gap : 0), z);
                }
                double[] knots = [0, 0, 0, 0, .. Enumerable.Range(1, 399).Select(i => i / 400d), 1, 1, 1, 1];
                var rim = new BSplineCurve(3, poles, knots);
                var back = above ? 2d : -2d;
                var start = new Point3d(0, back, z);
                var end = new Point3d(4, back, z);
                return above
                    ? [rim, new LineSegment3d(poles[^1], end), new LineSegment3d(end, start), new LineSegment3d(start, poles[0])]
                    : [new LineSegment3d(start, end), new LineSegment3d(end, poles[^1]), rim.Reverse(), new LineSegment3d(poles[0], start)];
            }
            return BrepPrimitives.CreateLoft([Profile(0), Profile(2)], degree: 1);
        }
    }
}
