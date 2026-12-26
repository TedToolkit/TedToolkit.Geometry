using Exact = TedToolkit.Geometry.BooleanSplineExactRational;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplineAnalyticEmptySourceProofTests
{
    // The source sheet crosses the outer branch twice along its first V edge. Projecting
    // these homogeneous controls first moves the whole edge outside the support.
    [Test]
    [Arguments("cylinder", 1d)]
    [Arguments("sphere", 1d)]
    [Arguments("cone", 1d)]
    [Arguments("torus", 4d)]
    public async Task Should_refuse_nominally_empty_mixed_radial_traces_with_two_actual_source_crossings(
        string kind, double outerRadius)
    {
        const double p = 1_688_849_860_263_936d;
        const double weight = .101;
        const double a = 170573835886657.9;
        const double b = 170573835886657.47;
        const double c = 170573835886657.56;
        var u = Exact.FromDouble(17) / Exact.FromDouble(21);
        var complement = Exact.One - u;
        var numerator = Exact.FromDouble(a) * complement * complement +
            Exact.FromDouble(2) * Exact.FromDouble(b) * complement * u + Exact.FromDouble(c) * u * u;
        var boundary = Exact.FromDouble(p) * Exact.FromDouble(weight);
        await Assert.That(Exact.FromDouble(a).CompareTo(boundary)).IsGreaterThan(0);
        await Assert.That(numerator.CompareTo(boundary)).IsLessThan(0);
        await Assert.That(numerator.CompareTo(boundary - Exact.FromDouble(weight))).IsGreaterThan(0);
        await Assert.That(Exact.FromDouble(c).CompareTo(boundary)).IsGreaterThan(0);

        // At z = 0, Cartesian evaluation at this large translation rounds
        // back to the radial foot and reports a nominal isolated contact on
        // curved meridians. Offset that edge and prove both crossings remain.
        var height = kind is "sphere" or "torus" ? -.0078125 : 0d;
        var radial = numerator - boundary + Exact.FromDouble(weight);
        await Assert.That((radial * radial + Exact.FromDouble(height) * Exact.FromDouble(height))
            .CompareTo(Exact.FromDouble(weight) * Exact.FromDouble(weight))).IsLessThan(0);

        var source = new HomogeneousBSplineSurface(2, 1,
            [new(new(a, 0, height), weight), new(new(a, 0, -.125 * weight), weight),
                new(new(b, 0, height), weight), new(new(b, 0, -.125 * weight), weight),
                new(new(c, 0, height), weight), new(new(c, 0, -.125 * weight), weight)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var cell = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source).Pieces.Span[0];
        await Assert.That(cell.Surface.ControlPoints.ToArray().Select(point => point.X - p)
            .SequenceEqual(new[] { 3.5, 3.5, -.75, -.75, .25, .25 })).IsTrue();
        var support = Support(kind, Frame3d.Identity.Translate(new(p - outerRadius, 0, 0)));
        var projected = new SplineIntersectionBezierPiece(cell.Surface, false, false);
        await Assert.That(projected.TryComposeImplicitField(support, out var nominalField)).IsTrue();
        await Assert.That(nominalField!.Polynomial.CoefficientBounds.Minimum).IsLessThan(0d);
        await Assert.That(nominalField.Polynomial.CoefficientBounds.Maximum).IsGreaterThan(0d);
        await Assert.That(projected.TryTraceImplicitCell(support, 1e-6, out var nominal)).IsTrue();
        await Assert.That(nominal!.Sections.IsEmpty && nominal.IsolatedContacts.IsEmpty && nominal.Junctions.IsEmpty).IsTrue();

        await Assert.That(cell.TryComposeImplicitField(support, out var field)).IsTrue();
        await Assert.That(field!.Relation).IsEqualTo(SplineImplicitFieldRelation.Unresolved);
        await Assert.That(cell.TryTraceImplicitCell(support, 1e-6, out var trace)).IsFalse();
        await Assert.That(trace).IsNull();
    }

    [Test]
    [Arguments("cylinder", 1d)]
    [Arguments("sphere", 1d)]
    [Arguments("cone", 1d)]
    [Arguments("torus", 4d)]
    public async Task Should_certify_mixed_radial_traces_whose_true_minimum_is_above_the_outer_radius(
        string kind, double outerRadius)
    {
        // The radial displacement has mixed quadratic coefficients but a
        // strictly positive minimum of 5/84. Negative height narrows the cone.
        var surface = new BSplineSurface(2, 1,
            [new(outerRadius + 3.5, 0, 0), new(outerRadius + 3.5, 0, -.125),
                new(outerRadius - .75, 0, 0), new(outerRadius - .75, 0, -.125),
                new(outerRadius + .25, 0, 0), new(outerRadius + .25, 0, -.125)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var cell = SurfaceIntersections.PrepareSplineIntersectionPatch(surface).Pieces.Span[0];
        var support = Support(kind, Frame3d.Identity);
        await Assert.That(cell.TryComposeImplicitField(support, out var field)).IsTrue();
        await Assert.That(field!.Polynomial.CoefficientBounds.Minimum).IsLessThan(0d);
        await Assert.That(field.Polynomial.CoefficientBounds.Maximum).IsGreaterThan(0d);
        await Assert.That(cell.TryTraceImplicitCell(support, 1e-6, out var trace)).IsTrue();
        await Assert.That(trace!.Sections.IsEmpty && trace.IsolatedContacts.IsEmpty && trace.Junctions.IsEmpty).IsTrue();
    }

    private static ISurface3d Support(string kind, Frame3d frame) => kind switch
    {
        "cylinder" => new CylinderSurface3d(frame, 1),
        "sphere" => new SphereSurface3d(frame, 1),
        "cone" => new ConeSurface3d(frame, 1, Math.Atan(1)),
        "torus" => new ToroidalSurface3d(frame, 3, 1),
        _ => throw new ArgumentOutOfRangeException(nameof(kind)),
    };
}
