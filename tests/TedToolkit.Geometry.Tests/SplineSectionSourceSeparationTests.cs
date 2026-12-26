using Exact = TedToolkit.Geometry.BooleanSplineExactRational;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplineSectionSourceSeparationTests
{
    private const double Station = 1_688_849_860_263_936d;
    private const double A = 1_688_849_860_263_927.25;
    private const double B = 1_688_849_860_263_973.25;

    [Test]
    [Arguments("plane")]
    [Arguments("cylinder")]
    [Arguments("sphere")]
    [Arguments("cone")]
    [Arguments("torus")]
    public async Task Should_reject_a_projected_section_that_the_entire_original_chart_cannot_reach(string kind)
    {
        // The authored chart has x−Station in [−8.75,−.01] at the retained sites.
        // Its projected .19 cut rounds to Station+.25, introducing a spurious crossing.
        const double cut = .19;
        var dx = EndDisplacement(cut);
        await Assert.That(dx.CompareTo(Exact.FromDouble(-.011))).IsGreaterThan(0);
        await Assert.That(dx.CompareTo(Exact.FromDouble(-.009))).IsLessThan(0);
        var cell = Restricted(cut);
        await Assert.That(cell.Surface.GetControlNetBounds().Max.X).IsEqualTo(Math.BitIncrement(Station));

        // The original radial range around the support axis is [7.25,15.991).
        // Its height is in [0,.125], so the sphere and the torus tube also
        // enclose it strictly and the upward cone only grows along the span.
        var support = Support(kind);
        var nominal = new SplineIntersectionBezierPiece(cell.Surface, false, false);
        await Assert.That(nominal.TryComposeImplicitField(support, out var projected)).IsTrue();
        if (kind != "torus")
        {
            await Assert.That(projected!.TryGetMonotoneSections(out var emitted)).IsTrue();
            await Assert.That(emitted.Length).IsEqualTo(1);
            var uv = emitted[0].Evaluate(emitted[0].SweepInterval.Midpoint);
            await Assert.That(EndDisplacement(uv.X).CompareTo(Exact.FromDouble(-.2))).IsLessThan(0);
        }
        await Assert.That(nominal.TryTraceImplicitCell(support, 1e-6, out var wrong)).IsTrue();
        await Assert.That(wrong!.Sections.Length).IsGreaterThan(0);

        await Assert.That(cell.TryComposeImplicitField(support, out var field)).IsTrue();
        await Assert.That(field!.Relation).IsEqualTo(SplineImplicitFieldRelation.Unresolved);
        await Assert.That(field.TryGetMonotoneSections(out var sections)).IsFalse();
        await Assert.That(sections).IsEmpty();
        await Assert.That(cell.TryTraceImplicitCell(support, 1e-6, out var trace)).IsFalse();
        await Assert.That(trace).IsNull();
    }

    [Test]
    [Arguments("plane")]
    [Arguments("cylinder")]
    [Arguments("sphere")]
    [Arguments("cone")]
    [Arguments("torus")]
    public async Task Should_keep_an_actual_crossing_of_the_same_original_chart(string kind)
    {
        const double cut = .2;
        await Assert.That(EndDisplacement(cut).CompareTo(Exact.FromDouble(.4))).IsGreaterThan(0);
        var cell = Restricted(cut);
        var support = Support(kind);
        await Assert.That(cell.TryComposeImplicitField(support, out var field)).IsTrue();
        if (kind != "torus")
        {
            await Assert.That(field!.TryGetMonotoneSections(out var sections)).IsTrue();
            await Assert.That(sections.Length).IsEqualTo(1);
        }
        await Assert.That(cell.TryTraceImplicitCell(support, 1e-6, out var trace)).IsTrue();
        await Assert.That(trace!.Sections.Length).IsGreaterThan(0);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_a_cylinder_generator_owned_by_the_later_source_piece(bool swap)
    {
        var chart = new BSplineSurface(1, 1,
            [new(.5, 0, 0), new(.5, 0, 1), new(1, 0, 0), new(1, 0, 1), new(1.5, 0, 0), new(1.5, 0, 1)],
            [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(swap ? chart.SwapUV() : chart);
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 1);
        for (var i = 0; i < 2; i++)
        {
            var cell = patch.Pieces.Span[i];
            await Assert.That(cell.TryComposeImplicitField(cylinder, out var field)).IsTrue();
            await Assert.That(field!.TryGetMonotoneSections(out var sections)).IsTrue();
            await Assert.That(sections.Length).IsEqualTo(i);
            await Assert.That(cell.TryTraceImplicitCell(cylinder, 1e-6, out var trace)).IsTrue();
            await Assert.That(trace!.Sections.Length).IsEqualTo(i);
        }
    }

    private static Exact EndDisplacement(double u) =>
        Exact.FromDouble(A - Station) + Exact.FromDouble(B - A) * Exact.FromDouble(u);

    private static SplineIntersectionBezierPiece Restricted(double cut)
    {
        var source = new BSplineSurface(1, 1,
            [new(A, 0, 0), new(A, 0, .125), new(B, 0, 0), new(B, 0, .125)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        return SurfaceIntersections.PrepareSplineIntersectionPatch(source, new(0, 0, cut, 1)).Pieces.Span[0];
    }

    private static ISurface3d Support(string kind)
    {
        var frame = Frame3d.Identity.Translate(new(Station - 16, 0, 0));
        return kind switch
        {
            "plane" => new PlanarSurface3d(new(Station, 0, 0), new(0, 1, 0), new(0, 0, 1)),
            "cylinder" => new CylinderSurface3d(frame, 16),
            "sphere" => new SphereSurface3d(frame, 16),
            "cone" => new ConeSurface3d(frame, 16, Math.Atan(.25)),
            "torus" => new ToroidalSurface3d(frame, 9, 7),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
    }
}
