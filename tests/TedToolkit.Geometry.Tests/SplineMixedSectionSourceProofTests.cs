namespace TedToolkit.Geometry.Tests;

internal sealed class SplineMixedSectionSourceProofTests
{
    [Test]
    [Arguments("plane")]
    [Arguments("cylinder")]
    [Arguments("sphere")]
    [Arguments("cone")]
    [Arguments("torus")]
    public async Task Should_refuse_a_phantom_section_despite_a_mixed_original_field(string kind)
    {
        // The exact displacement from x=p is 3.5−8.5u+5.25u² with minimum
        // 5/84 at 17/21. Along the .865 cut all source meridians stay strictly
        // outside the respective supports, even the cone at z=.125 (gain 1/32).
        // The clipped Cartesian chart instead ends at p−.25.
        const double p = 1_688_849_860_263_936d;
        const double a = p + 3.5;
        const double b = p - .75;
        const double c = p + .25;
        const double cut = .865;
        var source = new BSplineSurface(2, 1,
            [new(a, 0, 0), new(a, 0, .125), new(b, 0, 0), new(b, 0, .125), new(c, 0, 0), new(c, 0, .125)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(source, new(0, 0, cut, 1));
        var cell = patch.Pieces.Span[0];
        await Assert.That(cell.Surface.GetControlNetBounds().Min.X).IsEqualTo(Math.BitDecrement(p));
        var frame = Frame3d.Identity.Translate(new(p - 16, 0, 0));
        ISurface3d support = kind switch
        {
            "plane" => new PlanarSurface3d(new(p, 0, 0), new(0, 1, 0), new(0, 0, 1)),
            "cylinder" => new CylinderSurface3d(frame, 16),
            "sphere" => new SphereSurface3d(frame, 16),
            "cone" => new ConeSurface3d(frame, 16, Math.Atan(.25)),
            "torus" => new ToroidalSurface3d(frame, 9, 7),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
        var nominal = new SplineIntersectionBezierPiece(cell.Surface, false, false);
        await Assert.That(nominal.TryTraceImplicitCell(support, 1e-6, out var projected)).IsTrue();
        await Assert.That(projected!.Sections.Length).IsGreaterThan(0);
        var section = projected.Sections.Span[0];
        var uv = section.Evaluate(section.SweepInterval.Midpoint);
        await Assert.That(3.5 - 8.5 * uv.X + 5.25 * uv.X * uv.X).IsGreaterThan(.2);

        await Assert.That(cell.TryComposeImplicitField(support, out var field)).IsTrue();
        await Assert.That(field!.Relation).IsEqualTo(SplineImplicitFieldRelation.Unresolved);
        if (kind == "cone")
        {
            await Assert.That(nominal.TryComposeImplicitField(support, out var displayed)).IsTrue();
            await Assert.That(displayed!.TryGetMonotoneSections(out var before)).IsTrue();
            await Assert.That(before.Length).IsEqualTo(1);
            await Assert.That(field.TryGetMonotoneSections(out var after)).IsFalse();
            await Assert.That(after).IsEmpty();
        }
        await Assert.That(cell.TryTraceImplicitCell(support, 1e-6, out var trace)).IsFalse();
        await Assert.That(trace).IsNull();
    }
}
