namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class AnalyticNurbsBoundaryMoveParityTests
{
    [Test]
    [Arguments("sphere")]
    [Arguments("torus")]
    [Arguments("revolution")]
    [Arguments("extrusion")]
    public async Task Should_have_a_finite_bound_on_the_actual_nurbs_form_used_for_boundary_moves(string kind)
    {
        // Native boundary_moves.rs::analytic_nurb_evaluated_surfaces_have_move_bounds (#32903).
        // These public construction paths give the exact net on which the ordinary managed drop
        // can certify a boundary movement. In particular the sphere's poles require no normal
        // division for a bound on the surface itself (as distinct from an offset).
        var generator = new LineSegment3d(new(5, 0, 0), new(5, 0, 1)).ToBSplineCurve(new(0, 4));
        var surface = kind switch
        {
            "sphere" => SurfaceOfRevolution3d.CreateSphere(Frame3d.Identity, 10)
                .WithStepDomain(new(0, -90, 360, 90)).ToBSplineSurface(),
            "torus" => SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity, 10, 3)
                .WithStepDomain(new(0, 0, 360, 360)).ToBSplineSurface(),
            "revolution" => new SurfaceOfRevolution3d(Frame3d.Identity, generator)
                .WithStepDomain(new(0, 0, 180, 4)).ToBSplineSurface(),
            _ => new LinearExtrusionSurface3d(generator, new(0, 1, 0)).ToSplineForm(new(0, 0, 4, 3)),
        };
        var domain = surface.ActiveSurfaceBounds;
        var repair = new SurfaceDropBoundaryRepair(surface, domain);
        await Assert.That(repair.TryBoundPartials(new(domain.Min.X, domain.Max.X), new(domain.Min.Y, domain.Max.Y),
            out var speed)).IsTrue();
        await Assert.That(double.IsFinite(speed.X) && speed.X > 0 && double.IsFinite(speed.Y) && speed.Y > 0).IsTrue();

        // Sample the public exact spline evaluator on both chart boundaries and at
        // interior stations, including the sphere's poles and the rational knot lines.
        var maximumU = 0d;
        var maximumV = 0d;
        for (var i = 0; i <= 16; i++)
            for (var j = 0; j <= 16; j++)
            {
                var (_, du, dv) = surface.EvaluateWithDerivatives(domain.U.Evaluate(i / 16d), domain.V.Evaluate(j / 16d));
                maximumU = Math.Max(maximumU, du.Length);
                maximumV = Math.Max(maximumV, dv.Length);
            }
        await Assert.That(maximumU).IsLessThanOrEqualTo(speed.X + 1e-12 * Math.Max(1, speed.X));
        await Assert.That(maximumV).IsLessThanOrEqualTo(speed.Y + 1e-12 * Math.Max(1, speed.Y));
    }
}
