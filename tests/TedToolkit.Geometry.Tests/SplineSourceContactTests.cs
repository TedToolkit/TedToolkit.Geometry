namespace TedToolkit.Geometry.Tests;

internal sealed class SplineSourceContactTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_projected_touch_outside_the_original_radial_tolerance(bool sphere)
    {
        const double station = 1_688_849_860_263_936d;
        const double a = station + .25;
        const double b = station - .25;
        const double c = station + .5;
        const double cut = .669;
        const double h = cut / 4;
        var source = new BSplineSurface(2, 1,
            [new(a, -.25, -h), new(a, .25, -h), new(b, -.25, .25 - h), new(b, .25, .25 - h),
                new(c, -.25, .5 - h), new(c, .25, .5 - h)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var cell = SurfaceIntersections.PrepareSplineIntersectionPatch(source, new(0, 0, cut, 1)).Pieces.Span[0];
        var support = Support(station, sphere);
        var nominal = new SplineIntersectionBezierPiece(cell.Surface, false, false);
        await Assert.That(nominal.TryTraceImplicitCell(support, 1e-6, out var contact)).IsTrue();
        await Assert.That(contact!.IsolatedContacts.Length).IsEqualTo(1);
        var uv = contact.IsolatedContacts.Span[0];
        // Original x - station = 1/20 + 5/4 (u - 2/5)^2. In the projected
        // chart the controls round to .25, −.25, .25, giving a double zero.
        await Assert.That(uv.X).IsEqualTo(cut / 2).Within(1e-10);
        await Assert.That(uv.Y).IsEqualTo(.5).Within(1e-10);
        await Assert.That(.25 - uv.X + 1.25 * uv.X * uv.X).IsGreaterThan(.055);
        await Assert.That(cell.TryTraceImplicitCell(support, 1e-6, out var trace)).IsFalse();
        await Assert.That(trace).IsNull();
    }

    [Test]
    [Arguments(false, 0d)]
    [Arguments(true, 0d)]
    [Arguments(false, 1e-7)]
    [Arguments(true, 1e-7)]
    public async Task Should_keep_a_touch_within_model_tolerance_even_when_the_exact_gap_is_positive(
        bool sphere, double gap)
    {
        var source = new BSplineSurface(2, 1,
            [new(.25 + gap, -.25, -.25), new(.25 + gap, .25, -.25),
                new(-.25 + gap, -.25, 0), new(-.25 + gap, .25, 0),
                new(.25 + gap, -.25, .25), new(.25 + gap, .25, .25)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var cell = SurfaceIntersections.PrepareSplineIntersectionPatch(source).Pieces.Span[0];
        await Assert.That(cell.TryTraceImplicitCell(Support(0, sphere), 1e-6, out var trace)).IsTrue();
        await Assert.That(trace!.IsolatedContacts.Length).IsEqualTo(1);
    }

    private static ISurface3d Support(double station, bool sphere)
    {
        var frame = Frame3d.Identity.Translate(new(station - 16, 0, 0));
        return sphere ? new SphereSurface3d(frame, 16) : new CylinderSurface3d(frame, 16);
    }
}
