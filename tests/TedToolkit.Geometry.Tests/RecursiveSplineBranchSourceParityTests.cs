namespace TedToolkit.Geometry.Tests;

internal sealed class RecursiveSplineBranchSourceParityTests
{
    private const double Station = 1_688_849_860_263_936d;

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_refuse_a_false_branch_even_when_a_sibling_has_a_real_crossing(bool swap, bool cylinder)
    {
        const double cut = .19;
        var cell = Prepare(cut, swap);
        var support = Support(cylinder);
        var (left, right) = cell.Split(swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U);
        // x - Station = .25 - 28.5 t + 138 t² and the height runs from 0 to .125.
        // After clipping, the nominal poles have displacements .25, -2.25, .25.
        // The source crosses zero on the left and stays negative on the right:
        // both endpoints on the right are negative and the quadratic is convex.
        await Assert.That(Offset(0)).IsGreaterThan(0);
        await Assert.That(Offset(cut / 2)).IsLessThan(-1);
        await Assert.That(Offset(cut)).IsLessThan(-.18);
        await Assert.That(left.TryTraceImplicitCell(support, 1e-6, out var early)).IsTrue();
        await Assert.That(early!.Sections.Length).IsGreaterThan(0);
        await Assert.That(right.TryTraceImplicitCell(support, 1e-6, out var late)).IsFalse();
        await Assert.That(late).IsNull();

        var nominal = new SplineIntersectionBezierPiece(cell.Surface, false, false);
        await Assert.That(nominal.TryTraceImplicitCell(support, 1e-6, out var projected)).IsTrue();
        var stations = projected!.Sections.ToArray().Select(section =>
        {
            var uv = section.Evaluate(section.SweepInterval.Midpoint);
            return swap ? uv.Y : uv.X;
        }).ToArray();
        await Assert.That(stations.Any(t => t < cut / 2)).IsTrue();
        await Assert.That(stations.Any(t => t > cut / 2)).IsTrue();
        await Assert.That(cell.TryTraceImplicitCell(support, 1e-6, out var trace)).IsFalse();
        await Assert.That(trace).IsNull();

        // A .2 model band reaches the authored right endpoint at x−Station = −.1832.
        await Assert.That(cell.TryTraceImplicitCell(support, .2, out var near)).IsTrue();
        await Assert.That(near!.Sections.Length).IsEqualTo(stations.Length);
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_allow_both_original_brackets_even_when_the_nominal_roots_are_displaced(bool swap, bool cylinder)
    {
        const double cut = .2;
        await Assert.That(Offset(cut / 2)).IsLessThan(-1);
        await Assert.That(Offset(cut)).IsGreaterThan(.06);
        var cell = Prepare(cut, swap);
        await Assert.That(cell.TryTraceImplicitCell(Support(cylinder), 1e-6, out var trace)).IsTrue();
        var stations = trace!.Sections.ToArray().Select(section =>
        {
            var uv = section.Evaluate(section.SweepInterval.Midpoint);
            return swap ? uv.Y : uv.X;
        }).ToArray();
        await Assert.That(stations.Any(t => t < cut / 2)).IsTrue();
        await Assert.That(stations.Any(t => t > cut / 2)).IsTrue();
        await Assert.That(stations.All(t => Math.Abs(Offset(t)) > 1e-4)).IsTrue();
    }

    private static double Offset(double t) => .25 - 28.5 * t + 138 * t * t;

    private static SplineIntersectionBezierPiece Prepare(double cut, bool swap)
    {
        const double a = Station + .25;
        const double b = Station - 14;
        const double c = Station + 109.75;
        var source = new HomogeneousBSplineSurface(2, 1,
            [new(new(a, 0, 0), 1), new(new(a, 0, .125), 1), new(new(b, 0, 0), 1), new(new(b, 0, .125), 1),
                new(new(c, 0, 0), 1), new(new(c, 0, .125), 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var domain = swap ? new Bounds2d(0, 0, 1, cut) : new Bounds2d(0, 0, cut, 1);
        return SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(swap ? source.SwapUV() : source, domain)
            .Pieces.Span[0];
    }

    private static ISurface3d Support(bool cylinder) => cylinder
        ? new CylinderSurface3d(Frame3d.Identity.Translate(new(Station - 16, 0, 0)), 16)
        : new PlanarSurface3d(new(Station, 0, 0), new(0, 1, 0), new(0, 0, 1));
}
