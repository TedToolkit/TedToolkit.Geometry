using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanLoftContactTests
{
    /// <summary>Joins two independently capped lofts along their complete curved wall, preserving the outside box.</summary>
    [Test]
    [Arguments(40, 0d, false)]
    [Arguments(40, 1e-9, true)]
    [Arguments(400, 0d, true)]
    [Arguments(400, 1e-9, false)]
    public async Task Should_join_complete_opposed_walls_without_promoting_proximity_to_exact_identity(
        int spans, double delta, bool reverse)
    {
        var lower = Loft(spans, false, 0);
        var upper = Loft(spans, true, delta);
        var (first, second) = reverse ? (upper, lower) : (lower, upper);
        const double zone = 1e-7;
        var match = Brep.TryPairLoftWalls(first, second, zone, default, out var left, out var right);
        await Assert.That(match).IsTrue();
        if (delta != 0)
        {
            var a = first.GetFace(left).Surface;
            var b = second.GetFace(right).Surface;
            await Assert.That(SurfaceIntersections.CertifyBooleanCommonGrid(a, b).Map.HasValue).IsFalse();
        }
        var union = Brep.Boolean(first, second, BrepBooleanOperation.Union, zone);
        await Assert.That(union.IsManifoldSolid).IsTrue();
        await Assert.That(union.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(union.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(union.GetVolume(1e-8)).IsEqualTo(32d).Within(1e-6);
        await Assert.That(union.Faces.ToArray().All(face => face.Plane is not null)).IsTrue();
    }

    /// <summary>Rejects an offset outside the zone, a fold, a shifted trim, an unmatched side and a local crossing.</summary>
    [Test]
    public async Task Should_defer_incomplete_or_unordered_wall_contacts_to_the_general_merge()
    {
        var left = Loft(40, false, 0);
        await Assert.That(CanPair(Loft(40, true, 1e-6))).IsFalse();
        await Assert.That(CanPair(Loft(40, true, 0, width: 3))).IsFalse();
        await Assert.That(CanPair(Loft(40, true, 0, fold: true))).IsFalse();
        await Assert.That(CanPair(Loft(40, true, 0, split: true))).IsFalse();
        await Assert.That(CanPair(Loft(40, true, 1e-9, crossing: true))).IsFalse();
        var remote = new Vector3d(0, 0, 1e7);
        var raised = left.Translate(remote);
        var dipped = Loft(40, true, 1e-9, crossing: true).Translate(remote);
        await Assert.That(Brep.TryPairLoftWalls(raised, dipped, 1e-7, default, out _, out _)).IsFalse();
        await Assert.That(CanPair(Loft(40, false, 1e-9))).IsFalse();
        await Assert.That(() => Brep.Boolean(left, Loft(40, true, 0), BrepBooleanOperation.Union,
            cancellationToken: new(true))).Throws<OperationCanceledException>();

        bool CanPair(Brep other) => Brep.TryPairLoftWalls(left, other, 1e-7, default, out _, out _);
    }

    private static Brep Loft(int spans, bool upper, double delta, double width = 4,
        bool fold = false, bool split = false, bool crossing = false)
    {
        ImmutableArray<ICurve3d> Loop(double z)
        {
            var p = new Point3d[spans + 3];
            for (var i = 0; i < p.Length; i++)
            {
                var x = width * i / (spans + 2);
                var y = .04 * x * (4 - x) * (1 + z / 8) + delta * (1 + x + z) / 3;
                if (crossing && i == 21)
                    y -= 2e-8;
                if (fold && i == 21)
                    x -= .125;
                p[i] = new(x, y, z);
            }
            double[] knots = [0, 0, 0, 0, .. Enumerable.Range(1, spans - 1).Select(i => i / (double)spans), 1, 1, 1, 1];
            var seam = new BSplineCurve(3, p, knots);
            var far = upper ? 2d : -2d;
            var first = new Point3d(0, far, z);
            var last = new Point3d(width, far, z);
            if (split)
            {
                var cut = seam.Split(.5);
                var join = cut.Left.Evaluate(cut.Left.DomainEnd);
                return [cut.Left, new LineSegment3d(join, p[^1]), new LineSegment3d(p[^1], last), new LineSegment3d(last, first),
                    new LineSegment3d(first, p[0])];
            }
            return upper
                ? [seam, new LineSegment3d(p[^1], last), new LineSegment3d(last, first), new LineSegment3d(first, p[0])]
                : [new LineSegment3d(first, last), new LineSegment3d(last, p[^1]), seam.Reverse(), new LineSegment3d(p[0], first)];
        }
        return BrepPrimitives.CreateLoft([Loop(0), Loop(2)], degree: 1);
    }
}
