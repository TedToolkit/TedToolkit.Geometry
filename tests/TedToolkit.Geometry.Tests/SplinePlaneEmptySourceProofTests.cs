using Exact = TedToolkit.Geometry.BooleanSplineExactRational;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplinePlaneEmptySourceProofTests
{
    [Test]
    public async Task Should_refuse_a_nominally_empty_mixed_field_when_original_homogeneous_source_has_two_crossings()
    {
        const double p = 1_688_849_860_263_936d;
        const double weight = .101;
        const double a = 170573835886657.9;
        const double b = 170573835886657.47;
        const double c = 170573835886657.56;
        var u = Exact.FromDouble(17) / Exact.FromDouble(21);
        var complement = Exact.One - u;
        var minimumWitness = Exact.FromDouble(a) * complement * complement +
            Exact.FromDouble(2) * Exact.FromDouble(b) * complement * u + Exact.FromDouble(c) * u * u;
        var planeNumerator = Exact.FromDouble(p) * Exact.FromDouble(weight);
        // Positive endpoints and a negative interior witness prove two actual crossings.
        await Assert.That(Exact.FromDouble(a).CompareTo(planeNumerator)).IsGreaterThan(0);
        await Assert.That(minimumWitness.CompareTo(planeNumerator)).IsLessThan(0);
        await Assert.That(Exact.FromDouble(c).CompareTo(planeNumerator)).IsGreaterThan(0);
        var source = new HomogeneousBSplineSurface(2, 1,
            [new(new(a, 0, 0), weight), new(new(a, weight, 0), weight),
                new(new(b, 0, 0), weight), new(new(b, weight, 0), weight),
                new(new(c, 0, 0), weight), new(new(c, weight, 0), weight)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var cell = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source).Pieces.Span[0];
        // The Cartesian quadratic has positive minimum 5/84 despite its negative middle
        // Bernstein coefficient. It does not intersect the analytic plane.
        await Assert.That(cell.Surface.ControlPoints.ToArray().Select(point => point.X - p)
            .SequenceEqual(new[] { 3.5, 3.5, -.75, -.75, .25, .25 })).IsTrue();
        var plane = Plane(p);
        var projected = new SplineIntersectionBezierPiece(cell.Surface, false, false);
        await Assert.That(projected.TryComposeImplicitField(plane, out var nominalField)).IsTrue();
        await Assert.That(nominalField!.Polynomial.CoefficientBounds.Minimum).IsLessThan(0d);
        await Assert.That(nominalField.Polynomial.CoefficientBounds.Maximum).IsGreaterThan(0d);
        await Assert.That(projected.TryTraceImplicitCell(plane, 1e-6, out var nominal)).IsTrue();
        await Assert.That(nominal!.Sections.IsEmpty && nominal.IsolatedContacts.IsEmpty && nominal.Junctions.IsEmpty).IsTrue();

        await Assert.That(cell.TryComposeImplicitField(plane, out var field)).IsTrue();
        await Assert.That(field!.Relation).IsEqualTo(SplineImplicitFieldRelation.Unresolved);
        await Assert.That(cell.TryTraceImplicitCell(plane, 1e-6, out var actual)).IsFalse();
        await Assert.That(actual).IsNull();
    }

    [Test]
    public async Task Should_prove_the_empty_result_for_a_genuinely_positive_mixed_source_polynomial()
    {
        var surface = new BSplineSurface(2, 1,
            [new(3.5, 0, 0), new(3.5, 1, 0), new(-.75, 0, 0), new(-.75, 1, 0),
                new(.25, 0, 0), new(.25, 1, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var cell = SurfaceIntersections.PrepareSplineIntersectionPatch(surface).Pieces.Span[0];
        var plane = Plane(0);
        await Assert.That(cell.TryComposeImplicitField(plane, out var field)).IsTrue();
        await Assert.That(field!.Polynomial.CoefficientBounds.Minimum).IsLessThan(0d);
        await Assert.That(field.Polynomial.CoefficientBounds.Maximum).IsGreaterThan(0d);
        await Assert.That(cell.TryTraceImplicitCell(plane, 1e-6, out var trace)).IsTrue();
        await Assert.That(trace!.Sections.IsEmpty && trace.IsolatedContacts.IsEmpty && trace.Junctions.IsEmpty).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_native_shared_upper_edge_suppression_and_emit_the_later_lower_edge(bool swap)
    {
        var surface = new BSplineSurface(1, 1,
            [new(-1, 0, 0), new(-1, 1, 0), new(0, 0, 0), new(0, 1, 0),
                new(1, 0, 0), new(1, 1, 0)],
            [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        if (swap)
            surface = surface.SwapUV();
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(surface);
        await Assert.That(patch.Pieces.Length).IsEqualTo(2);
        var earlier = patch.Pieces.Span[0];
        var later = patch.Pieces.Span[1];
        await Assert.That(swap ? earlier.ContinuesAfterV : earlier.ContinuesAfterU).IsTrue();
        await Assert.That(swap ? later.ContinuesAfterV : later.ContinuesAfterU).IsFalse();
        var plane = Plane(0);
        await Assert.That(earlier.TryComposeImplicitField(plane, out var first)).IsTrue();
        await Assert.That(first!.TryGetMonotoneSections(out var suppressed)).IsTrue();
        await Assert.That(suppressed).IsEmpty();
        await Assert.That(earlier.TryTraceImplicitCell(plane, 1e-6, out var empty)).IsTrue();
        await Assert.That(empty!.Sections.IsEmpty && empty.IsolatedContacts.IsEmpty && empty.Junctions.IsEmpty).IsTrue();

        await Assert.That(later.TryTraceImplicitCell(plane, 1e-6, out var trace)).IsTrue();
        await Assert.That(trace!.Sections.Length).IsEqualTo(1);
        await Assert.That(trace.IsolatedContacts.IsEmpty && trace.Junctions.IsEmpty).IsTrue();
    }

    private static PlanarSurface3d Plane(double x) => new(new(x, 0, 0), new(0, 1, 0), new(0, 0, 1));
}
