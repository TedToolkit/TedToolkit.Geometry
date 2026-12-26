using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

// query/offset_wall.rs::sheet_offset_bound with the wavy and tilted fixtures in surface/offset_wall_tests.rs.
internal sealed class OffsetSheetBoundParityTests
{
    private static readonly BrepFaceId Face = new(0);

    [Test]
    public async Task Should_prove_the_measured_inward_sheet_over_a_permuted_affine_chart_through_ops()
    {
        var original = BrepPrimitives.CreateSurfaceSheet(Patch((_, _) => 0));
        var target = Patch((_, _) => -2).ReverseU().SwapUV().Reparameterize(new(-3, 10, 3, 14));
        var wall = BrepConverter.ToRecord(original);
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreateSurfaceSheet(target));
        var gap = BrepOperations.GetOffsetSheetBound(wall, Face, sheet, Face, 2, 1e-5);
        await Assert.That(gap ?? double.PositiveInfinity).IsLessThanOrEqualTo(1e-5);
        await Assert.That(BrepOperations.GetOffsetSheetBound(wall, Face, sheet, Face, 1, .01)).IsNull();
        await Assert.That(original.ReverseSheetOrientation().GetOffsetSheetBound(Face,
            BrepPrimitives.CreateSurfaceSheet(target), Face, 2, .01)).IsNull();
    }

    [Test]
    public async Task Should_prove_the_entire_taper_at_the_loose_budget_and_refuse_the_tight_one()
    {
        var wall = BrepPrimitives.CreateSurfaceSheet(Patch((_, _) => 0));
        var sheet = BrepPrimitives.CreateSurfaceSheet(Patch((u, _) => -2 - .1 * u));
        var bound = wall.GetOffsetSheetBound(Face, sheet, Face, 2.05, .1);
        await Assert.That(bound ?? -1).IsGreaterThan(.0499);
        await Assert.That(bound ?? 1).IsLessThanOrEqualTo(.1);
        await Assert.That(wall.GetOffsetSheetBound(Face, sheet, Face, 2.05, .02)).IsNull();
    }

    [Test]
    public async Task Should_bound_the_imported_bicubic_offset_and_distinguish_three_and_sixty_microns_of_drift()
    {
        // The pinned 60 × 40 cubic sheet carries a height-four bump on its four interior poles.
        var source = Patch((u, v) => u is > 0 and < 1 && v is > 0 and < 1 ? 4 : 0, 60, 40);
        var wall = BrepPrimitives.CreateSurfaceSheet(source.SwapUV());
        if (!source.TryFitNormalOffset(2, 1e-4, out var fitted, out _))
            throw new InvalidOperationException("The pinned wavy sheet requires a certified spline fit.");
        var original = BrepPrimitives.CreateSurfaceSheet(fitted);
        await Assert.That(wall.GetOffsetSheetBound(Face, original, Face, 2, .04) ?? 1).IsLessThanOrEqualTo(.04);
        var drift = Move(.003);
        var near = wall.GetOffsetSheetBound(Face, drift, Face, 2, .04);
        await Assert.That(near ?? -1).IsGreaterThan(.0029);
        await Assert.That(near ?? 1).IsLessThanOrEqualTo(.04);
        var far = Move(.06);
        await Assert.That(wall.GetOffsetSheetBound(Face, far, Face, 2, .04)).IsNull();
        var loose = wall.GetOffsetSheetBound(Face, far, Face, 2, .1);
        await Assert.That(loose ?? -1).IsGreaterThan(.059);
        await Assert.That(loose ?? 1).IsLessThanOrEqualTo(.1);

        Brep Move(double shift)
        {
            var points = fitted.ControlPoints.ToArray();
            for (var i = 0; i < points.Length; i++)
                points[i] = points[i] with { Z = points[i].Z + shift };
            return BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(fitted.DegreeU, fitted.DegreeV,
                points, fitted.KnotsU, fitted.KnotsV));
        }
    }

    [Test]
    public async Task Should_charge_the_kept_certificate_and_refuse_an_unverified_offset_label()
    {
        var basis = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 1, 1));
        var form = new PlanarSurface3d(new(0, 0, .999), new(1, 0, 0), new(0, 1, 0))
            .CreatePatch(new(0, 0, 1, 1)).ElevateDegreeU(3).ElevateDegreeV(3);
        var wall = BrepPrimitives.CreateSurfaceSheet(basis.SwapUV());
        var proved = Labelled(.002);
        var bound = wall.GetOffsetSheetBound(Face, proved, Face, 1, .01);
        await Assert.That(bound ?? -1).IsGreaterThan(.0029);
        await Assert.That(bound ?? 1).IsLessThanOrEqualTo(.01);
        await Assert.That(wall.GetOffsetSheetBound(Face, proved, Face, 1, .0025)).IsNull();
        await Assert.That(wall.GetOffsetSheetBound(Face, Labelled(.0001), Face, 1, .01)).IsNull();

        Brep Labelled(double allowance) => BrepPrimitives.CreateSurfaceSheetCore(form, null,
            new OffsetFaceDefinition(basis, 1, allowance), Brep.DefaultTolerance, false, null, out _);
    }

    [Test]
    public async Task Should_refuse_an_interior_disagreement_even_when_all_four_corners_agree()
    {
        var wall = BrepPrimitives.CreateSurfaceSheet(Patch((_, _) => 0));
        var bump = BrepPrimitives.CreateSurfaceSheet(Patch((u, v) => u is > 0 and < 1 && v is > 0 and < 1 ? -1.5 : -2));
        await Assert.That(wall.GetOffsetSheetBound(Face, bump, Face, 2, .1)).IsNull();
        var round = BrepPrimitives.CreateSphere(default, 2);
        await Assert.That(wall.GetOffsetSheetBound(Face, round, Face, 2, .1)).IsNull();
        await Assert.That(() => wall.GetOffsetSheetBound(Face, bump, Face, 0, .1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => wall.GetOffsetSheetBound(Face, bump, Face, 1, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => wall.GetOffsetSheetBound(Face, bump, new(1), 1, .1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => wall.GetOffsetSheetBound(Face, bump, Face, 1, .1, new(true))).Throws<OperationCanceledException>();
    }

    private static BSplineSurface Patch(Func<double, double, double> depth, double width = 100, double height = 20)
    {
        var poles = new Point3d[16];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 4; j++)
                poles[4 * i + j] = new(width * i / 3, height * j / 3, depth(i / 3d, j / 3d));
        double[] knots = [0, 0, 0, 0, 1, 1, 1, 1];
        return new(3, 3, poles, knots, knots);
    }
}
