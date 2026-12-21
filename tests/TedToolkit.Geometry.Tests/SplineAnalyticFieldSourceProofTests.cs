using Exact = TedToolkit.Geometry.BooleanSplineExactRational;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplineAnalyticFieldSourceProofTests
{
    [Test]
    [Arguments("cylinder", 1d)]
    [Arguments("sphere", 1d)]
    [Arguments("cone", 1d)]
    [Arguments("torus", 3d)]
    public async Task Should_refuse_a_nominally_empty_analytic_field_when_the_restricted_source_actually_crosses_it(
        string kind, double outerRadius)
    {
        // The exact homogeneous linear restriction starts below x=p,
        // whereas the nominal restricted control projects to p+1 ULP.
        // At z=0 each support has its chosen outer point at x=p.
        const double p = 1_688_849_860_263_936d;
        const double weight = 1;
        const double a = 1_688_849_860_263_927.25;
        const double b = 1_688_849_860_263_973.25;
        const double cut = .19;
        var u = Exact.FromDouble(cut);
        var first = Exact.FromDouble(a) * (Exact.One - u) + Exact.FromDouble(b) * u;
        var target = Exact.FromDouble(p) * Exact.FromDouble(weight);
        await Assert.That(first.CompareTo(target)).IsLessThan(0);
        await Assert.That(first.CompareTo(Exact.FromDouble(p - 1) * Exact.FromDouble(weight))).IsGreaterThan(0);
        await Assert.That(Exact.FromDouble(b).CompareTo(target)).IsGreaterThan(0);
        var source = new HomogeneousBSplineSurface(1, 1,
            [new(new(a, 0, 0), weight), new(new(a, 0, .125 * weight), weight),
                new(new(b, 0, 0), weight), new(new(b, 0, .125 * weight), weight)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var patch = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, new(cut, 0, 1, 1));
        var cell = patch.Pieces.Span[0];
        await Assert.That(cell.Surface.GetControlNetBounds().Min.X).IsEqualTo(Math.BitIncrement(p));
        var support = Support(kind, Frame3d.Identity.Translate(new(p - outerRadius, 0, 0)));

        var projected = new SplineIntersectionBezierPiece(cell.Surface, false, false);
        await Assert.That(projected.TryComposeImplicitField(support, out var nominal)).IsTrue();
        await Assert.That(nominal!.Relation).IsEqualTo(SplineImplicitFieldRelation.Separated);
        await Assert.That(projected.TryTraceImplicitCell(support, 1e-6, out var empty)).IsTrue();
        await Assert.That(empty!.Sections.Length).IsEqualTo(0);

        await Assert.That(cell.TryComposeImplicitField(support, out var field)).IsTrue();
        await Assert.That(field!.Polynomial.CoefficientBounds.Minimum).IsGreaterThan(1e-12);
        await Assert.That(field.Relation).IsEqualTo(SplineImplicitFieldRelation.Unresolved);
        await Assert.That(field.TryGetMonotoneSections(out _)).IsFalse();
        await Assert.That(cell.TryTraceImplicitCell(support, 1e-6, out var trace)).IsFalse();
        await Assert.That(trace).IsNull();
    }

    [Test]
    public async Task Should_not_call_a_nominal_cylinder_generator_coincident_when_raw_poles_lie_on_each_side()
    {
        const double weight = .174;
        const double q = .17433984374999997 * 1_125_899_906_842_624d;
        const double p = 1.001953125 * 1_125_899_906_842_624d;
        var next = Math.BitIncrement(q);
        var numerator = Exact.FromDouble(p) * Exact.FromDouble(weight);
        await Assert.That(Exact.FromDouble(q).CompareTo(numerator)).IsLessThan(0);
        await Assert.That(Exact.FromDouble(next).CompareTo(numerator)).IsGreaterThan(0);
        var source = new HomogeneousBSplineSurface(1, 1,
            [new(new(q, 0, 0), weight), new(new(q, 0, weight), weight),
                new(new(next, 0, 0), weight), new(new(next, 0, weight), weight)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var patch = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source);
        var cell = patch.Pieces.Span[0];
        var cylinder = new CylinderSurface3d(Frame3d.Identity.Translate(new(p - 1, 0, 0)), 1);
        var projected = new SplineIntersectionBezierPiece(cell.Surface, false, false);
        await Assert.That(projected.TryComposeImplicitField(cylinder, out var nominal)).IsTrue();
        await Assert.That(nominal!.Relation).IsEqualTo(SplineImplicitFieldRelation.OnSurface);
        await Assert.That(cell.TryComposeImplicitField(cylinder, out var field)).IsTrue();
        await Assert.That(field!.Relation).IsEqualTo(SplineImplicitFieldRelation.Unresolved);
        await Assert.That(cell.TryTraceImplicitCell(cylinder, 1e-6, out _)).IsFalse();
    }

    [Test]
    [Arguments("cylinder")]
    [Arguments("sphere")]
    [Arguments("cone")]
    [Arguments("torus")]
    public async Task Should_keep_an_ordinary_prepared_cell_certified_apart_from_each_analytic_support(string kind)
    {
        var cell = SurfaceIntersections.PrepareSplineIntersectionPatch(new BSplineSurface(1, 1,
            [new(10, 0, 0), new(10, 0, .125), new(11, 0, 0), new(11, 0, .125)],
            [0, 0, 1, 1], [0, 0, 1, 1])).Pieces.Span[0];
        var support = Support(kind, Frame3d.Identity);
        await Assert.That(cell.TryComposeImplicitField(support, out var field)).IsTrue();
        await Assert.That(field!.Relation).IsEqualTo(SplineImplicitFieldRelation.Separated);
        await Assert.That(field.TryGetMonotoneSections(out var sections)).IsTrue();
        await Assert.That(sections).IsEmpty();
        await Assert.That(cell.TryTraceImplicitCell(support, 1e-6, out var trace)).IsTrue();
        await Assert.That(trace!.Sections.Length).IsEqualTo(0);
    }

    private static ISurface3d Support(string kind, Frame3d frame) => kind switch
    {
        "cylinder" => new CylinderSurface3d(frame, 1),
        "sphere" => new SphereSurface3d(frame, 1),
        "cone" => new ConeSurface3d(frame, 1, Math.Atan(1)),
        "torus" => new ToroidalSurface3d(frame, 2, 1),
        _ => throw new ArgumentOutOfRangeException(nameof(kind)),
    };
}
