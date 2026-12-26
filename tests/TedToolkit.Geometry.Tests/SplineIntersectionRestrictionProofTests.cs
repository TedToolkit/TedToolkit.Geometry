namespace TedToolkit.Geometry.Tests;

internal sealed class SplineIntersectionRestrictionProofTests
{
    /// <summary>Ports restricted_solver_piece_encloses_nonrepresentable_corner on both chart axes.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_enclose_the_exact_source_corner_before_projection(bool swap)
    {
        var source = CreateBilinear(swap);
        var domain = swap ? new Bounds2d(.125, .1, .875, .75) : new Bounds2d(.1, .125, .75, .875);
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(source, domain);
        await Assert.That(patch.Surface.ActiveSurfaceBounds).IsEqualTo(domain);
        await Assert.That(patch.Pieces.Length).IsEqualTo(1);
        var piece = patch.Pieces.Span[0];
        var proof = piece.ControlProof!;
        // In units of 2^-55 the exact binary64 input parameter .1 has an integer representation.
        const long scale = 36_028_797_018_963_968;
        const long exact = scale + 6 * 3_602_879_701_896_397L;
        var corner = proof.ReadWorldControl(0).X;
        await Assert.That((long)(corner.Low * scale)).IsLessThanOrEqualTo(exact);
        await Assert.That((long)(corner.High * scale)).IsGreaterThanOrEqualTo(exact);
        await Assert.That(corner.High - corner.Low).IsGreaterThan(0);
        await Assert.That(corner.High - corner.Low).IsLessThan(1e-12);

        // A slab just below the rounded lower control is outside its nominal bounding box.
        // The authoritative interval crosses that float, so the actual public pair test cannot discard it.
        var x = Math.BitDecrement(piece.Surface.GetControlNetBounds().Min.X);
        var slab = SurfaceIntersections.PrepareSplineIntersectionPatch(new BSplineSurface(1, 1,
            [new(x, .25, -.25), new(x, .25, .25), new(x, .5, -.25), new(x, .5, .25)], [0, 0, 1, 1], [0, 0, 1, 1]));
        await Assert.That(x).IsGreaterThanOrEqualTo(patch.IntersectionHull.Min.X);
        await Assert.That(piece.ClassifyIntersectionWith(slab.Pieces.Span[0])).IsNotEqualTo(SplineIntersectionCellRelation.Separated);
    }

    /// <summary>Ports restriction_keeps_near_edge_and_rejects_outside_domain with partial overlap.</summary>
    [Test]
    public async Task Should_apply_the_native_natural_edge_snap_and_reject_an_outside_rectangle()
    {
        var source = CreateBilinear(false);
        var near = Math.ScaleB(1, -42);
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(source, new(near, -.2, .5, 1.2));
        await Assert.That(patch.Surface.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(0, 0, .5, 1));
        await Assert.That(patch.Pieces.Span[0].Surface.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(0, 0, .5, 1));
        await Assert.That(() => SurfaceIntersections.PrepareSplineIntersectionPatch(source, new(2, 0, 3, 1)))
            .Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Checks the owning one-sided controls at a representable degree-multiplicity knot.</summary>
    [Test]
    public async Task Should_read_each_side_from_the_owning_span_at_a_degree_multiplicity_knot()
    {
        Point3d[] points = [new(1, 0, 0), new(1, 1, 0), new(2, 0, 0), new(2, 1, 0),
            new(8, 0, 0), new(8, 1, 0)];
        var source = new BSplineSurface(1, 1, points, [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var left = SurfaceIntersections.PrepareSplineIntersectionPatch(source, new(0, 0, .5, 1));
        var right = SurfaceIntersections.PrepareSplineIntersectionPatch(source, new(.5, 0, 1, 1));
        var a = left.Pieces.Span[0].ControlProof!.ReadWorldControl(2).X;
        var b = right.Pieces.Span[0].ControlProof!.ReadWorldControl(0).X;
        await Assert.That(a.Low).IsLessThanOrEqualTo(2);
        await Assert.That(a.High).IsGreaterThanOrEqualTo(2);
        await Assert.That(b.Low).IsLessThanOrEqualTo(2);
        await Assert.That(b.High).IsGreaterThanOrEqualTo(2);
        var before = left.Pieces.Span[0].ControlProof!.DerivativeRange(new(1, 0, 0), alongU: true);
        var after = right.Pieces.Span[0].ControlProof!.DerivativeRange(new(1, 0, 0), alongU: true);
        await Assert.That(before.Low).IsLessThanOrEqualTo(1);
        await Assert.That(before.High).IsGreaterThanOrEqualTo(1);
        await Assert.That(after.Low).IsLessThanOrEqualTo(6);
        await Assert.That(after.High).IsGreaterThanOrEqualTo(6);
        await Assert.That(before.High).IsLessThan(after.Low);
    }

    /// <summary>Ports restriction_preserves_trim_degree_limit_on_both_axes for the uncut high-degree axis.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_enforce_the_kernel_trim_degree_limit_even_when_only_the_other_axis_is_cut(bool swap)
    {
        const int degree = 18;
        var knots = new double[2 * (degree + 1)];
        Array.Fill(knots, 1, degree + 1, degree + 1);
        var points = new Point3d[2 * (degree + 1)];
        for (var i = 0; i <= degree; i++)
        {
            points[2 * i] = new(i, 0, 0);
            points[2 * i + 1] = new(i, 1, 0);
        }
        var source = new BSplineSurface(degree, 1, points, knots, [0, 0, 1, 1]);
        if (swap)
            source = source.SwapUV();
        var domain = swap ? new Bounds2d(.1, 0, .9, 1) : new Bounds2d(0, .1, 1, .9);
        await Assert.That(() => SurfaceIntersections.PrepareSplineIntersectionPatch(source, domain)).Throws<ArithmeticException>();
    }

    /// <summary>Ports astra_exact_half_net_has_outward_cartesian_hull through the public Split method.</summary>
    [Test]
    public async Task Should_preserve_outward_cartesian_projection_after_a_rational_half_split()
    {
        var source = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1], [1, 1, 2, 2]);
        var prepared = SurfaceIntersections.PrepareSplineIntersectionPatch(source);
        var (left, right) = prepared.Pieces.Span[0].Split(SurfaceParameterAxis.U);
        var exactLower = 2d / 3;
        var exactUpper = Math.BitIncrement(exactLower);
        await Assert.That(left.ControlProof!.ReadWorldControl(2).X.Low).IsLessThanOrEqualTo(exactLower);
        await Assert.That(left.ReadIntersectionHull().Max.X).IsGreaterThanOrEqualTo(exactUpper);
        await Assert.That(right.ControlProof!.ReadWorldControl(0).X.High).IsGreaterThanOrEqualTo(exactUpper);
        await Assert.That(left.Surface.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(0, 0, .5, 1));
        await Assert.That(right.Surface.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(.5, 0, 1, 1));
    }

    /// <summary>Ports subnormal_halves_and_restrict_enclose_exact_value, where z(1/2) is 29 eta / 32.</summary>
    [Test]
    public async Task Should_enclose_the_subnormal_midpoint_through_both_halves()
    {
        double[] z = [-1, 6, -1, -2, 7, -5];
        var points = new Point3d[12];
        for (var i = 0; i < z.Length; i++)
        {
            points[2 * i] = new(i / 8d, 0, z[i] * double.Epsilon);
            points[2 * i + 1] = new(i / 8d, 1, z[i] * double.Epsilon);
        }
        var source = new BSplineSurface(5, 1, points, [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1], [0, 0, 1, 1]);
        var prepared = SurfaceIntersections.PrepareSplineIntersectionPatch(source);
        var (left, right) = prepared.Pieces.Span[0].Split(SurfaceParameterAxis.U);
        var before = left.ControlProof!.ReadWorldControl(10).Z;
        var after = right.ControlProof!.ReadWorldControl(0).Z;
        await Assert.That(before.Low).IsLessThanOrEqualTo(0);
        await Assert.That(before.High).IsGreaterThanOrEqualTo(double.Epsilon);
        await Assert.That(after.Low).IsLessThanOrEqualTo(0);
        await Assert.That(after.High).IsGreaterThanOrEqualTo(double.Epsilon);
    }

    private static BSplineSurface CreateBilinear(bool swap)
    {
        var source = new BSplineSurface(1, 1, [new(1, 0, 0), new(1, 1, 0), new(7, 0, 0), new(7, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        return swap ? source.SwapUV() : source;
    }

    [Test]
    public async Task Should_keep_a_certified_shallow_transverse_angle_distinct_from_parallel_normals()
    {
        const double slope = 4e-9;
        var flat = SurfaceIntersections.PrepareSplineIntersectionPatch(new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]));
        var tilted = SurfaceIntersections.PrepareSplineIntersectionPatch(new BSplineSurface(1, 1,
            [new(0, 0, -slope / 2), new(0, 1, -slope / 2), new(1, 0, slope / 2), new(1, 1, slope / 2)],
            [0, 0, 1, 1], [0, 0, 1, 1]));
        var first = flat.Pieces.Span[0];
        var second = tilted.Pieces.Span[0];
        await Assert.That(first.TryGetControlNormalCone(out var a)).IsTrue();
        await Assert.That(second.TryGetControlNormalCone(out var b)).IsTrue();
        await Assert.That(a.HalfAngle).IsLessThan(1e-12);
        await Assert.That(b.HalfAngle).IsLessThan(1e-12);
        await Assert.That(a.Axis.AngleTo(b.Axis)).IsEqualTo(Math.Atan(slope)).Within(1e-14);
        await Assert.That(first.ClassifyIntersectionWith(second)).IsEqualTo(SplineIntersectionCellRelation.Transverse);
    }

    [Test]
    public async Task Should_contract_the_outward_derivative_bounds_at_a_flat_polynomial_contact()
    {
        // The native boundary-search fixture contains a sixth-order contact. Its exact values close to zero
        // must remain enclosed by the deep halves while the derivative intervals still contract locally.
        var points = new Point3d[49];
        for (var u = 0; u <= 6; u++)
        for (var v = 0; v <= 6; v++)
            points[7 * u + v] = new(u / 6d, v / 6d, 64 * (Power(u, .37) + Power(v, .64)));
        double[] knots = [0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1];
        var source = new BSplineSurface(6, 6, points, knots, knots);
        var cell = SurfaceIntersections.PrepareSplineIntersectionPatch(source).Pieces.Span[0];
        var site = new Point2d(.3652, .6360);
        for (var depth = 0; depth < 13; depth++)
        {
            var mid = cell.Surface.ActiveSurfaceBounds.U.Midpoint;
            var (lower, upper) = cell.Split(SurfaceParameterAxis.U);
            cell = site.X < mid ? lower : upper;
            mid = cell.Surface.ActiveSurfaceBounds.V.Midpoint;
            (lower, upper) = cell.Split(SurfaceParameterAxis.V);
            cell = site.Y < mid ? lower : upper;
        }
        var bounds = cell.Surface.ActiveSurfaceBounds;
        var proof = cell.ControlProof!;
        var (_, du, dv) = source.EvaluateWithDerivatives(site.X, site.Y);
        var uRange = proof.DerivativeRange(new(0, 0, 1), alongU: true);
        var vRange = proof.DerivativeRange(new(0, 0, 1), alongU: false);
        var actualU = du.Z * bounds.Width;
        var actualV = dv.Z * bounds.Height;
        await Assert.That(uRange.Low).IsLessThanOrEqualTo(actualU);
        await Assert.That(uRange.High).IsGreaterThanOrEqualTo(actualU);
        await Assert.That(vRange.Low).IsLessThanOrEqualTo(actualV);
        await Assert.That(vRange.High).IsGreaterThanOrEqualTo(actualV);
        await Assert.That(uRange.High).IsLessThan(0);
        await Assert.That(vRange.High).IsLessThan(0);

        static double Power(int i, double center) => Math.Pow(-center, 6 - i) * Math.Pow(1 - center, i);
    }
}
