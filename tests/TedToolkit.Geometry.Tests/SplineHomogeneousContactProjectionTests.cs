using Exact = TedToolkit.Geometry.BooleanSplineExactRational;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplineHomogeneousContactProjectionTests
{
    [Test]
    [Arguments("sphere", 1d)]
    [Arguments("torus", 4d)]
    public async Task Should_retain_the_local_model_gap_of_a_projected_homogeneous_touch(string kind, double outerRadius)
    {
        const double p = 1_688_849_860_263_936d;
        const double weight = .101;
        const double a = 170573835886657.9;
        const double b = 170573835886657.47;
        const double c = 170573835886657.56;
        var source = new HomogeneousBSplineSurface(2, 1,
            [new(new(a, 0, 0), weight), new(new(a, 0, -.125 * weight), weight),
                new(new(b, 0, 0), weight), new(new(b, 0, -.125 * weight), weight),
                new(new(c, 0, 0), weight), new(new(c, 0, -.125 * weight), weight)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var cell = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source).Pieces.Span[0];
        var support = Support(kind, Frame3d.Identity.Translate(new(p - outerRadius, 0, 0)));
        var projected = new SplineIntersectionBezierPiece(cell.Surface, false, false);
        await Assert.That(projected.TryTraceImplicitCell(support, 1e-6, out var nominal)).IsTrue();
        await Assert.That(nominal!.IsolatedContacts.Length).IsEqualTo(1);

        // The nominal sheet touches at the rounded outer generator. At the same
        // station the authored homogeneous poles are more than .007 inside it.
        var uv = nominal.IsolatedContacts.Span[0];
        await Assert.That(Math.Abs(uv.Y)).IsLessThan(1e-8);
        var u = Exact.FromDouble(uv.X);
        var v = Exact.One - u;
        var numerator = Exact.FromDouble(a) * v * v +
            Exact.FromDouble(2) * Exact.FromDouble(b) * u * v + Exact.FromDouble(c) * u * u;
        var shift = numerator / Exact.FromDouble(weight) - Exact.FromDouble(p);
        await Assert.That(shift.CompareTo(Exact.FromDouble(-.007))).IsLessThan(0);
        await Assert.That(shift.CompareTo(Exact.FromDouble(-.01))).IsGreaterThan(0);

        await Assert.That(cell.TryTraceImplicitCell(support, 1e-6, out var refused)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(cell.TryTraceImplicitCell(support, .02, out var accepted)).IsTrue();
        await Assert.That(accepted!.IsolatedContacts.Length).IsEqualTo(1);
    }

    private static ISurface3d Support(string kind, Frame3d frame) => kind switch
    {
        "sphere" => new SphereSurface3d(frame, 1),
        "torus" => new ToroidalSurface3d(frame, 3, 1),
        _ => throw new ArgumentOutOfRangeException(nameof(kind)),
    };
}
