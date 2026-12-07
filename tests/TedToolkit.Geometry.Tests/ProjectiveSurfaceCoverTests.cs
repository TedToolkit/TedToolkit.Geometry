namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectiveSurfaceCoverTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    [Arguments("projective-adjacent")]
    [Arguments("projective-separated")]
    [Arguments("projective-wrapped-cylinder")]
    public async Task Should_prove_the_pinned_coincident_covers_at_nonuniform_parameter_speed(string key)
    {
        var observations = await SolidCoreReference.ReadObservations("coincident_surface_cover",
            "TEDTOOLKIT_COINCIDENT_SURFACE_COVER_REFERENCE");
        var native = observations[key];
        var cylinder = key == "projective-wrapped-cylinder";
        var cover = cylinder ? SurfaceSplineForm.Create(new CylinderFaceLabel(Frame3d.Identity, 2), new(0, 0, Math.Tau, 1)).Spline :
            Graph(0, 1);
        var other = cylinder ? WrappedPatch() : Graph(1, 2, key == "projective-separated" ? .01 : 0, projective: true);
        var result = cover.CoverCoincidentSurface(other, Tolerance);
        await Assert.That(result.Status == CoincidentSurfaceCoverStatus.Covered).IsEqualTo(native[0] == 1);
        if (native[0] != 1)
        {
            await Assert.That(result.Status).IsEqualTo(CoincidentSurfaceCoverStatus.NotProved);
            return;
        }

        var map = result.OtherMap!.Value;
        await Assert.That(map.IsAffine).IsFalse();
        await Assert.That(map.ProjectiveRateU!.Value).IsEqualTo(cylinder ? 3 : 2).Within(1e-12);
        await Assert.That(map.ProjectiveRateV ?? 1).IsEqualTo(cylinder ? 1 : .5).Within(1e-12);
        await Assert.That(result.MaximumGap!.Value).IsLessThan(1e-9);
        await Assert.That(result.CrossedSeams).IsEqualTo(cylinder ? SurfaceSeamDirections.U : SurfaceSeamDirections.None);
        var active = result.Surface!.ActiveSurfaceBounds;
        await Assert.That(active.MaximumBoundaryDistanceTo(cylinder ? new(0, 0, 4, 1.5) : new(0, 0, 2, 1))).IsLessThan(1e-12);
        await CheckMappedPoints(result, other, cylinder);
        var nativeCenter = new Point3d(native[14], native[15], native[16]);
        var nativeU = .5 * (native[6] + native[8]);
        if (cylinder)
            nativeU = ConicSplineForm.ParameterAtAngle(nativeU * Math.PI / 180);
        await Assert.That(result.Surface.Evaluate(nativeU, .5 * (native[7] + native[9])).OffsetFrom(nativeCenter).Length).IsLessThan(2e-8);
        if (cylinder)
            await Assert.That(cover.CoverCoincidentSurface(other, Tolerance, allowWrappedSeams: false).Status)
                .IsEqualTo(CoincidentSurfaceCoverStatus.NotProved);
    }

    [Test]
    public async Task Should_prove_a_projective_chart_with_axis_exchange_and_reversal()
    {
        var other = Graph(1, 2, projective: true).SwapUV().ReverseU().Reparameterize(new(-5, 2, -3, 8));
        var result = Graph(0, 1).CoverCoincidentSurface(other, Tolerance);
        await Assert.That(result.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        var map = result.OtherMap!.Value;
        await Assert.That(map.SwapAxes).IsTrue();
        await Assert.That(map.ReverseV).IsTrue();
        await Assert.That(map.ReversesOrientation).IsFalse();
        await Assert.That(map.ProjectiveRateU!.Value).IsEqualTo(2d).Within(1e-12);
        await Assert.That(map.ProjectiveRateV!.Value).IsEqualTo(.5).Within(1e-12);
        await CheckMappedPoints(result, other, periodic: false);
    }

    [Test]
    [Arguments("affine-rounded-adjacent")]
    [Arguments("projective-rounded-adjacent")]
    [Arguments("projective-rounded-cylinder")]
    public async Task Should_match_native_coverage_when_the_image_of_an_interior_knot_rounds(string key)
    {
        var observations = await SolidCoreReference.ReadObservations("coincident_surface_cover",
            "TEDTOOLKIT_COINCIDENT_SURFACE_COVER_REFERENCE");
        var native = observations[key];
        var cylinder = key.EndsWith("cylinder", StringComparison.Ordinal);
        var affine = key.StartsWith("affine", StringComparison.Ordinal);
        var original = cylinder ? ReadCylinder() : Graph(0, 1);
        double[] knots = cylinder ? [.125] : affine ? [.3] : [.375, .5, .625];
        var other = (cylinder ? WrappedPatch() : Graph(1, 2, projective: !affine)).InsertKnotsU(knots);
        var result = original.CoverCoincidentSurface(other, Tolerance);
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(result.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        var map = result.OtherMap!.Value;
        await Assert.That(map.IsAffine).IsEqualTo(affine);
        await Assert.That(result.CrossedSeams).IsEqualTo(cylinder ? SurfaceSeamDirections.U : SurfaceSeamDirections.None);
        await Assert.That(knots.Any(knot => !ExactVectorAlignment.HaveSameProjectiveParameter(knot, 0, 1,
            map.Map(new(knot, .5)).X, map.TargetDomain.Min.X, map.TargetDomain.Max.X, map.ProjectiveRateU ?? 1))).IsTrue();
        await Assert.That(result.MaximumGap!.Value).IsGreaterThan(0);
        await Assert.That(result.MaximumGap!.Value).IsLessThan(1e-9);
        await CheckMappedPoints(result, other, periodic: cylinder);
        var kept = result.Surface!.ActiveSurfaceBounds;
        await Assert.That(kept.Min.X).IsEqualTo(native[2]).Within(1e-12);
        await Assert.That(kept.Max.X).IsEqualTo(cylinder ? native[4] / 90 : native[4]).Within(1e-10);
    }

    [Test]
    public async Task Should_include_the_rounding_from_translating_a_stored_knot_to_the_positive_period()
    {
        var original = ReadCylinder();
        var patch = SurfaceSplineForm.Create(new CylinderFaceLabel(Frame3d.Identity, 2),
            new(1.5 * Math.PI, .5, 2.5 * Math.PI, 1.5)).Spline.Reparameterize(new(-1, .5, 1, 1.5)).InsertKnotU(-.4);
        await Assert.That(ExactVectorAlignment.HasExactOffset(-.4, -.4 + 4, 4)).IsFalse();
        var result = original.CoverCoincidentSurface(patch, Tolerance);
        await Assert.That(result.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        await Assert.That(result.OtherMap!.Value.TargetDomain).IsEqualTo(patch.ActiveSurfaceBounds);
        await Assert.That(result.OtherMap!.Value.IsAffine).IsTrue();
        await Assert.That(result.CrossedSeams).IsEqualTo(SurfaceSeamDirections.U);
        await Assert.That(result.MaximumGap!.Value).IsGreaterThan(0);
        await Assert.That(result.MaximumGap!.Value).IsLessThan(1e-9);
        await CheckMappedPoints(result, patch, periodic: true);
    }

    [Test]
    public async Task Should_refuse_mapped_knots_that_collapse_or_cannot_meet_the_gap_budget()
    {
        var original = Graph(0, 1);
        var crowded = Graph(1, 2, projective: true).InsertKnotU(.5).InsertKnotU(double.BitIncrement(.5));
        var result = original.CoverCoincidentSurface(crowded, Tolerance);
        await Assert.That(result.Status).IsEqualTo(CoincidentSurfaceCoverStatus.NotProved);
        await Assert.That(result.Surface).IsNull();
        await Assert.That(original.ActiveSurfaceBounds).IsEqualTo(Unit);
    }

    [Test]
    public async Task Should_reject_the_same_boundary_with_an_interior_weight_mismatch()
    {
        var patch = WrappedPatch().ElevateDegreeV(4);
        var weights = patch.Weights.ToArray();
        // At V=.5 the three weight changes cancel in both the denominator and the weighted Z coordinate.
        weights[6] *= 1.03;
        weights[7] *= .96;
        weights[8] *= 1.03;
        var changed = new BSplineSurface(2, 4, patch.ControlPoints, patch.KnotsU, patch.KnotsV, weights);
        foreach (var u in new[] { 0d, .125, .25, .5, 1d })
            foreach (var v in new[] { 0d, .25, .5, .75, 1d })
                if (v is 0 or .5 or 1 || u is 0 or .5 or 1)
                    await Assert.That(changed.Evaluate(u, v).OffsetFrom(patch.Evaluate(u, v)).Length).IsLessThan(1e-12);
        await Assert.That(changed.Evaluate(.125, .25).OffsetFrom(patch.Evaluate(.125, .25)).Length).IsGreaterThan(1e-4);
        var cover = SurfaceSplineForm.Create(new CylinderFaceLabel(Frame3d.Identity, 2), new(0, 0, Math.Tau, 1)).Spline;
        var result = cover.CoverCoincidentSurface(changed, Tolerance);
        await Assert.That(result.Status).IsEqualTo(CoincidentSurfaceCoverStatus.NotProved);
    }

    private static async Task CheckMappedPoints(CoincidentSurfaceCover result, BSplineSurface other, bool periodic)
    {
        var cover = new PeriodicSplineSurface3d(result.Surface!).WithPeriodicAxes(periodic, false);
        var map = result.OtherMap!.Value;
        foreach (var u in new[] { 0d, .125, .25, .5, .875, 1d })
            foreach (var v in new[] { 0d, .27, .63, 1d })
            {
                var source = new Point2d(map.SourceDomain.U.Evaluate(u), map.SourceDomain.V.Evaluate(v));
                var target = map.Map(source);
                var actual = cover.Evaluate(target.X, target.Y);
                await Assert.That(actual.OffsetFrom(other.Evaluate(source.X, source.Y)).Length).IsLessThan(1e-10);
            }
    }

    internal static BSplineSurface Graph(double lo, double hi, double shift = 0, bool projective = false, double rateV = .5)
    {
        var rows = new[] { (lo, lo * lo), ((lo + hi) / 2, lo * hi), (hi, hi * hi) };
        var points = new Point3d[6];
        for (var i = 0; i < rows.Length; i++)
        {
            var (x, z) = rows[i];
            points[2 * i] = new(x, 0, z + shift);
            points[2 * i + 1] = new(x, 1, z + .2 * (1 + x) + shift);
        }
        return new(2, 1, points, [0, 0, 0, 1, 1, 1], [0, 0, 1, 1],
            projective ? [1, rateV, 2, 2 * rateV, 4, 4 * rateV] : []);
    }

    internal static BSplineSurface WrappedPatch()
    {
        var w = Math.Sqrt(.5);
        Point3d[] points = [new(0, -2, .5), new(0, -2, 1.5), new(2, -2, .5), new(2, -2, 1.5),
            new(2, 0, .5), new(2, 0, 1.5), new(2, 2, .5), new(2, 2, 1.5), new(0, 2, .5), new(0, 2, 1.5)];
        return new(2, 1, points, [0, 0, 0, .25, .25, 1, 1, 1], [0, 0, 1, 1],
            [1, 1, 1.5 * w, 1.5 * w, 2.25, 2.25, 4.5 * w, 4.5 * w, 9, 9]);
    }

    private static BSplineSurface ReadCylinder() =>
        SurfaceSplineForm.Create(new CylinderFaceLabel(Frame3d.Identity, 2), new(0, 0, Math.Tau, 1)).Spline;
}
