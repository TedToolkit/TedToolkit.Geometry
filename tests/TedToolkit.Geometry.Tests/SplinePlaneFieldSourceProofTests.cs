using Exact = TedToolkit.Geometry.BooleanSplineExactRational;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplinePlaneFieldSourceProofTests
{
    [Test]
    public async Task Should_not_call_a_projected_coplanar_net_on_the_plane_when_the_original_homogeneous_poles_straddle_it()
    {
        // The source numerators are distinct adjacent doubles whose Cartesian projection
        // collides. There is a true sign change about the plane in homogeneous coordinates.
        const double weight = .174;
        const double q = .17433984374999997 * 1_125_899_906_842_624d;
        const double p = 1.001953125 * 1_125_899_906_842_624d;
        var next = Math.BitIncrement(q);
        var planeNumerator = Exact.FromDouble(p) * Exact.FromDouble(weight);
        await Assert.That(Exact.FromDouble(q).CompareTo(planeNumerator)).IsLessThan(0);
        await Assert.That(Exact.FromDouble(next).CompareTo(planeNumerator)).IsGreaterThan(0);
        var source = new HomogeneousBSplineSurface(1, 1,
            [new(new(q, 0, 0), weight), new(new(q, 0, weight), weight),
                new(new(next, weight, 0), weight), new(new(next, weight, weight), weight)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(source.ControlPoints[0].Numerator.X / source.ControlPoints[0].Weight).IsEqualTo(p);
        await Assert.That(source.ControlPoints[2].Numerator.X / source.ControlPoints[2].Weight).IsEqualTo(p);
        var patch = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source);
        var cell = patch.Pieces.Span[0];
        var plane = Plane(p);
        var projected = new SplineIntersectionBezierPiece(cell.Surface, false, false);
        await Assert.That(projected.TryComposeImplicitField(plane, out var nominal)).IsTrue();
        await Assert.That(nominal!.Relation).IsEqualTo(SplineImplicitFieldRelation.OnSurface);
        await Assert.That(cell.TryComposeImplicitField(plane, out var field)).IsTrue();
        await Assert.That(field!.Polynomial.MaximumAbsoluteCoefficient).IsEqualTo(0d);
        await Assert.That(field.Relation).IsEqualTo(SplineImplicitFieldRelation.Unresolved);
        await Assert.That(cell.TryTraceImplicitCell(plane, 1e-6, out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_the_nominal_empty_plane_field_when_an_actual_restricted_source_crosses_the_plane()
    {
        // Like the pinned restricted_solver_piece_encloses_nonrepresentable_corner case,
        // the cut is not exactly representable. Here the resulting homogeneous surface
        // really crosses the plane in the retained domain, but the projected cut row is
        // strictly above it by one binary64 ULP.
        const double p = 1_688_849_860_263_936d;
        const double weight = 1;
        const double a = 1_688_849_860_263_927.25;
        const double b = 1_688_849_860_263_973.25;
        const double cut = .19;
        var u = Exact.FromDouble(cut);
        var first = Exact.FromDouble(a) * (Exact.One - u) + Exact.FromDouble(b) * u;
        var target = Exact.FromDouble(p) * Exact.FromDouble(weight);
        await Assert.That(first.CompareTo(target)).IsLessThan(0);
        await Assert.That(Exact.FromDouble(b).CompareTo(target)).IsGreaterThan(0);
        var source = new HomogeneousBSplineSurface(1, 1,
            [new(new(a, 0, 0), weight), new(new(a, weight, 0), weight),
                new(new(b, 0, 0), weight), new(new(b, weight, 0), weight)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var patch = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, new(cut, 0, 1, 1));
        var cell = patch.Pieces.Span[0];
        var plane = Plane(p);
        await Assert.That(cell.Surface.GetControlNetBounds().Min.X).IsEqualTo(Math.BitIncrement(p));
        var projected = new SplineIntersectionBezierPiece(cell.Surface, false, false);
        await Assert.That(projected.TryComposeImplicitField(plane, out var nominal)).IsTrue();
        await Assert.That(nominal!.Relation).IsEqualTo(SplineImplicitFieldRelation.Separated);
        await Assert.That(projected.TryTraceImplicitCell(plane, 1e-6, out var empty)).IsTrue();
        await Assert.That(empty!.Sections.Length).IsEqualTo(0);

        await Assert.That(cell.TryComposeImplicitField(plane, out var field)).IsTrue();
        await Assert.That(field!.Polynomial.CoefficientBounds.Minimum).IsGreaterThan(1e-12);
        await Assert.That(field.Relation).IsEqualTo(SplineImplicitFieldRelation.Unresolved);
        await Assert.That(field.TryGetMonotoneSections(out _)).IsFalse();
        await Assert.That(cell.TryTraceImplicitCell(plane, 1e-6, out var trace)).IsFalse();
        await Assert.That(trace).IsNull();
    }

    [Test]
    public async Task Should_keep_certified_plane_on_and_apart_relations_for_ordinary_prepared_cells()
    {
        var chart = SurfaceIntersections.PrepareSplineIntersectionPatch(new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(0, 0, 1), new(0, 1, 1)], [0, 0, 1, 1], [0, 0, 1, 1]));
        var cell = chart.Pieces.Span[0];
        await Assert.That(cell.TryComposeImplicitField(Plane(0), out var on)).IsTrue();
        await Assert.That(on!.Relation).IsEqualTo(SplineImplicitFieldRelation.OnSurface);
        await Assert.That(cell.TryComposeImplicitField(Plane(1), out var apart)).IsTrue();
        await Assert.That(apart!.Relation).IsEqualTo(SplineImplicitFieldRelation.Separated);
        await Assert.That(apart.TryGetMonotoneSections(out var sections)).IsTrue();
        await Assert.That(sections).IsEmpty();
        await Assert.That(cell.TryTraceImplicitCell(Plane(1), 1e-6, out var trace)).IsTrue();
        await Assert.That(trace!.Sections.Length).IsEqualTo(0);
    }

    private static PlanarSurface3d Plane(double x) => new(new(x, 0, 0), new(0, 1, 0), new(0, 0, 1));
}
