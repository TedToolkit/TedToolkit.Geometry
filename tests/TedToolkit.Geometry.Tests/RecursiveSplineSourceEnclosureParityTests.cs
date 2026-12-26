namespace TedToolkit.Geometry.Tests;

internal sealed class RecursiveSplineSourceEnclosureParityTests
{
    private const double Station = 1_688_849_860_263_936d;

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_refuse_a_rounded_crossing_after_restriction_and_both_child_splits(bool swap, bool cylinder)
    {
        // In local coordinates x = -8.75 + 46 u. At the binary64 cut .19 the source
        // stays more than .009 inside both supports. The nominal cut lands .25 outside.
        var support = Support(cylinder);
        foreach (var piece in Pieces(.19, swap))
        {
            await Assert.That(piece.Surface.GetControlNetBounds().Max.X).IsEqualTo(Math.BitIncrement(Station));
            var nominal = new SplineIntersectionBezierPiece(piece.Surface, false, false);
            await Assert.That(nominal.TryTraceImplicitCell(support, 1e-6, out var wrong)).IsTrue();
            await Assert.That(wrong!.Sections.Length).IsEqualTo(1);

            await Assert.That(piece.TryComposeImplicitField(support, out var field)).IsTrue();
            await Assert.That(field!.TryGetMonotoneSections(out var sections)).IsFalse();
            await Assert.That(sections).IsEmpty();
            await Assert.That(piece.TryTraceImplicitCell(support, 1e-6, out var trace)).IsFalse();
            await Assert.That(trace).IsNull();
        }
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_retain_an_authored_crossing_inside_the_descendants(bool swap, bool cylinder)
    {
        var support = Support(cylinder);
        foreach (var piece in Pieces(.20, swap))
        {
            await Assert.That(piece.TryComposeImplicitField(support, out var field)).IsTrue();
            await Assert.That(field!.TryGetMonotoneSections(out var sections)).IsTrue();
            await Assert.That(sections.Length).IsEqualTo(1);
            await Assert.That(piece.TryTraceImplicitCell(support, 1e-6, out var trace)).IsTrue();
            await Assert.That(trace!.Sections.Length).IsEqualTo(1);
        }
    }

    /// <summary>Extends restricted_solver_piece_encloses_nonrepresentable_corner through successive half cuts.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_enclose_the_authored_nonrepresentable_corner_in_the_grandchild(bool swap)
    {
        HomogeneousPoint3d[] poles = [new(new(1, 0, 0), 1), new(new(1, 1, 0), 1),
            new(new(7, 0, 0), 1), new(new(7, 1, 0), 1)];
        var source = new HomogeneousBSplineSurface(1, 1, poles, [0, 0, 1, 1], [0, 0, 1, 1]);
        var domain = swap ? new Bounds2d(.125, .1, .875, .75) : new Bounds2d(.1, .125, .75, .875);
        var patch = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(swap ? source.SwapUV() : source, domain);
        var child = patch.Pieces.Span[0].Split(SurfaceParameterAxis.U).Lower.Split(SurfaceParameterAxis.V).Lower;
        const long scale = 36_028_797_018_963_968;
        const long exact = scale + 6 * 3_602_879_701_896_397L;
        var corner = child.ControlProof!.ReadWorldControl(0).X;
        await Assert.That((long)(corner.Low * scale)).IsLessThanOrEqualTo(exact);
        await Assert.That((long)(corner.High * scale)).IsGreaterThanOrEqualTo(exact);
        await Assert.That(corner.High - corner.Low).IsGreaterThan(0);
        await Assert.That(corner.High - corner.Low).IsLessThan(1e-12);
    }

    private static SplineIntersectionBezierPiece[] Pieces(double cut, bool swap)
    {
        const double a = 1_688_849_860_263_927.25;
        const double b = 1_688_849_860_263_973.25;
        var source = new HomogeneousBSplineSurface(1, 1,
            [new(new(a, 0, 0), 1), new(new(a, 0, .125), 1), new(new(b, 0, 0), 1), new(new(b, 0, .125), 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var domain = swap ? new Bounds2d(0, 0, 1, cut) : new Bounds2d(0, 0, cut, 1);
        var patch = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(swap ? source.SwapUV() : source, domain);
        var root = patch.Pieces.Span[0];
        var child = root.Split(swap ? SurfaceParameterAxis.U : SurfaceParameterAxis.V).Upper;
        var grandchild = child.Split(swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U).Upper;
        return [root, child, grandchild];
    }

    private static ISurface3d Support(bool cylinder) => cylinder
        ? new CylinderSurface3d(Frame3d.Identity.Translate(new(Station - 16, 0, 0)), 16)
        : new PlanarSurface3d(new(Station, 0, 0), new(0, 1, 0), new(0, 0, 1));
}
