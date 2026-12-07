using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class CoincidentSurfaceCoverTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    [Arguments("bilinear-safe")]
    [Arguments("bilinear-fold")]
    [Arguments("polynomial-adjacent")]
    [Arguments("polynomial-contained")]
    [Arguments("polynomial-separated")]
    [Arguments("rational-cylinder")]
    public async Task Should_match_the_native_coverage_and_preserve_the_original_chart(string name)
    {
        var reference = (await SolidCoreReference.ReadObservations("coincident_surface_cover",
            "TEDTOOLKIT_COINCIDENT_SURFACE_COVER_REFERENCE"))[name];
        var rational = name == "rational-cylinder";
        var bilinear = name.StartsWith("bilinear", StringComparison.Ordinal);
        var first = bilinear ? Bilinear(1) : rational ? Cylinder(0, 1) : Graph(0, 1);
        var other = name switch
        {
            "bilinear-safe" => Bilinear(1.9),
            "bilinear-fold" => Bilinear(2.5),
            "polynomial-contained" => Graph(0, 2),
            "polynomial-separated" => Graph(1, 2, .01),
            "rational-cylinder" => Cylinder(1, 2),
            _ => Graph(1, 2),
        };
        Bounds2d? window = name == "polynomial-contained" ? new(.125, .25, .375, .75) : null;
        var before = first.ControlPoints.ToArray();
        var cover = first.CoverCoincidentSurface(other, Tolerance, window);
        await Assert.That(first.ActiveSurfaceBounds).IsEqualTo(Unit);
        await Assert.That(first.ControlPoints.SequenceEqual(before)).IsTrue();
        await Assert.That(cover.Status == CoincidentSurfaceCoverStatus.Covered).IsEqualTo(reference[0] == 1);
        await Assert.That(cover.Status == CoincidentSurfaceCoverStatus.FoldNotProved).IsEqualTo(reference[1] == 1);
        if (reference[0] == 0)
        {
            await Assert.That(cover.Surface).IsNull();
            if (name == "bilinear-fold")
                await Assert.That(cover.Fold!.Value.Status).IsEqualTo(SurfaceFoldStatus.NormalNotProved);
            return;
        }

        var wanted = name switch
        {
            "bilinear-safe" => new Bounds2d(0, 0, 1.9, 1),
            "polynomial-contained" => new(.25, .25, .75, .75),
            "rational-cylinder" => new(0, 1, 1, 2),
            _ => new(1, 0, 2, 1),
        };
        var map = cover.OtherMap!.Value;
        var surface = cover.Surface!;
        await Assert.That(cover.MaximumGap!.Value).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(map.TargetDomain.MaximumBoundaryDistanceTo(wanted)).IsLessThan(2e-12);
        await Assert.That(surface.ActiveSurfaceBounds.MaximumBoundaryDistanceTo(Unit.Union(wanted))).IsLessThan(2e-12);
        await CompareMappedPoints(surface, map, other);
        // The native general path adds padding. Its midpoint still evaluates in the common chart.
        var nativeMiddle = new Point2d(.5 * (reference[6] + reference[8]), .5 * (reference[7] + reference[9]));
        var nativePoint = new Point3d(reference[14], reference[15], reference[16]);
        await Assert.That(surface.Evaluate(nativeMiddle.X, nativeMiddle.Y).OffsetFrom(nativePoint).Length).IsLessThan(2e-8);
        if (window.HasValue)
            await Assert.That(ReferenceEquals(first, surface)).IsTrue();
    }

    [Test]
    public async Task Should_infer_axis_exchange_and_reversal_in_a_retimed_chart()
    {
        var original = Graph(1, 2);
        var moved = original.SwapUV().ReverseU().Reparameterize(new(-5, 2, -3, 8));
        var cover = Graph(0, 1).CoverCoincidentSurface(moved, Tolerance);
        await Assert.That(cover.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        var map = cover.OtherMap!.Value;
        await Assert.That(map.SwapAxes).IsTrue();
        await Assert.That(map.ReverseV).IsTrue();
        await Assert.That(map.ReversesOrientation).IsFalse();
        await CompareMappedPoints(cover.Surface!, map, moved);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_merge_sewn_faces_with_independently_bounded_spline_supports(bool exchange)
    {
        var first = BrepPrimitives.CreateRectangularSplineSheet(Graph(0, 1), null);
        var other = Graph(1, 2);
        if (exchange)
            other = other.SwapUV().ReverseU().Reparameterize(new(-5, 2, -3, 8));
        var second = BrepPrimitives.CreateRectangularSplineSheet(other, null);
        var sewn = BrepStitcher.IntoShell([first, second], Tolerance).Body;
        await Assert.That(sewn.Faces.Length).IsEqualTo(2);
        var seam = Enumerable.Range(0, sewn.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => sewn.GetRadialEdgeUses(id).Length == 2);
        var record = BrepConverter.ToRecordWithRadialUses(sewn);
        var covered = BrepConverter.ToKernel(BrepOperations.MergeFaces(record));
        await Assert.That(covered.Faces.Length).IsEqualTo(1);
        await Assert.That(covered.GetFace(new(0)).NurbsForm.ActiveSurfaceBounds.MaximumBoundaryDistanceTo(new(0, 0, 2, 1)))
            .IsLessThan(2e-12);
        await Assert.That(covered.GetFaceArea(new(0))).IsEqualTo(sewn.GetFaceArea(new(0)) + sewn.GetFaceArea(new(1))).Within(2e-7);
        var kept = BrepConverter.ToKernel(BrepOperations.MergeFaces(record, [seam]));
        await Assert.That(kept.Faces.Length).IsEqualTo(2);
        await Assert.That(sewn.Faces.Length).IsEqualTo(2);
    }

    private static async Task CompareMappedPoints(BSplineSurface cover, SurfaceCoverMap map, BSplineSurface other)
    {
        foreach (var u in new[] { 0d, .31, 1d })
            foreach (var v in new[] { 0d, .67, 1d })
            {
                var from = new Point2d(map.SourceDomain.U.Evaluate(u), map.SourceDomain.V.Evaluate(v));
                var to = map.Map(from);
                await Assert.That(cover.Evaluate(to.X, to.Y).OffsetFrom(other.Evaluate(from.X, from.Y)).Length).IsLessThan(2e-12);
            }
    }

    private static BSplineSurface Bilinear(double end) => new(1, 1,
        [default, new(0, 1, 0), new(end, 0, 0), new(end, 1 - end / 2, 0)],
        [0, 0, end, end], [0, 0, 1, 1]);

    private static BSplineSurface Graph(double lo, double hi, double shift = 0)
    {
        var rows = new[] { (lo, lo * lo), ((lo + hi) / 2, lo * hi), (hi, hi * hi) };
        var points = new Point3d[6];
        for (var i = 0; i < rows.Length; i++)
        {
            var (x, z) = rows[i];
            points[2 * i] = new(x, 0, z + shift);
            points[2 * i + 1] = new(x, 1, z + .2 * (1 + x) + shift);
        }
        return new(2, 1, points, [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
    }

    private static BSplineSurface Cylinder(double lo, double hi)
    {
        var w = Math.Sqrt(.5);
        return new(2, 1, [new(1, 0, lo), new(1, 0, hi), new(1, 1, lo), new(1, 1, hi), new(0, 1, lo), new(0, 1, hi)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, w, w, 1, 1]);
    }
}
