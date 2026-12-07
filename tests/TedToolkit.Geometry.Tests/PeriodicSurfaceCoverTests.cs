using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class PeriodicSurfaceCoverTests
{
    private const double Tolerance = 1e-6;
    private const double Quarter = Math.PI / 2;
    private static readonly CylinderFaceLabel Cylinder = new(Frame3d.Identity, 2);

    [Test]
    [Arguments("wrapped-cylinder", 3, 5, SurfaceSeamDirections.U)]
    [Arguments("cylinder-at-seam", 3, 4, SurfaceSeamDirections.None)]
    [Arguments("cylinder-contained-arc", 1, 3, SurfaceSeamDirections.None)]
    [Arguments("wrapped-torus", 3, 5, SurfaceSeamDirections.Both)]
    public async Task Should_keep_the_native_period_and_bound_the_gap_in_each_wrapped_piece(string name, int start,
        int end, SurfaceSeamDirections crossed)
    {
        var results = await SolidCoreReference.ReadObservations("coincident_surface_cover",
            "TEDTOOLKIT_COINCIDENT_SURFACE_COVER_REFERENCE");
        var native = results[name];
        var torus = name == "wrapped-torus";
        IBrepFaceLabel label = torus ? new TorusFaceLabel(Frame3d.Identity, 5, 1, 0) : Cylinder;
        var full = SurfaceSplineForm.Create(label, new(0, 0, Math.Tau, torus ? Math.Tau : 1));
        var other = SurfaceSplineForm.Create(label, new(start * Quarter, torus ? start * Quarter : .5,
            end * Quarter, torus ? end * Quarter : 1.5)).Spline;

        var result = full.Spline.CoverCoincidentSurface(other, Tolerance);
        await Assert.That(result.Status == CoincidentSurfaceCoverStatus.Covered).IsEqualTo(native[0] == 1);
        await Assert.That(result.CrossedSeams).IsEqualTo(crossed);
        await Assert.That(result.MaximumGap!.Value).IsLessThan(Tolerance);
        var cover = result.Surface!;
        var map = result.OtherMap!.Value;
        await Assert.That(cover.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(native[2] / 90,
            native[3], native[4] / 90, torus ? native[5] / 90 : 1.5));
        await Assert.That(full.Spline.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(0, 0, 4, torus ? 4 : 1));
        await Assert.That(map.TargetDomain).IsEqualTo(new Bounds2d(start, torus ? start : .5, end, torus ? end : 1.5));

        var periodic = new PeriodicSplineSurface3d(cover).WithPeriodicAxes(periodicU: true, periodicV: torus);
        foreach (var u in new[] { 0d, .25, .5, .75, 1d })
            foreach (var v in new[] { 0d, .25, .5, .75, 1d })
            {
                var from = new Point2d(map.SourceDomain.U.Evaluate(u), map.SourceDomain.V.Evaluate(v));
                var to = map.Map(from);
                await Assert.That(periodic.Evaluate(to.X, to.Y).OffsetFrom(other.Evaluate(from.X, from.Y)).Length).IsLessThan(1e-11);
            }
        var nativeUv = full.ToSplineParameters(new((native[6] + native[8]) * Math.PI / 360,
            (native[7] + native[9]) * (torus ? Math.PI / 180 : 1) / 2));
        await Assert.That(cover.Evaluate(nativeUv.X, nativeUv.Y)
            .OffsetFrom(new(native[14], native[15], native[16])).Length).IsLessThan(1e-10);

        var seamFree = full.Spline.CoverCoincidentSurface(other, Tolerance, allowWrappedSeams: false);
        await Assert.That(seamFree.Status).IsEqualTo(crossed == SurfaceSeamDirections.None
            ? CoincidentSurfaceCoverStatus.Covered : CoincidentSurfaceCoverStatus.NotProved);
    }

    [Test]
    public async Task Should_map_a_whole_period_copy_to_the_original_chart_when_crossing_is_disabled()
    {
        var support = SurfaceSplineForm.Create(Cylinder, new(0, 0, Math.Tau, 1)).Spline;
        var patch = support.Extract(new(.25, .25, 1.25, .75)).Reparameterize(new(8.25, .25, 9.25, .75));
        var result = support.CoverCoincidentSurface(patch, Tolerance, allowWrappedSeams: false);
        await Assert.That(result.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        await Assert.That(ReferenceEquals(result.Surface, support)).IsTrue();
        await Assert.That(result.CrossedSeams).IsEqualTo(SurfaceSeamDirections.None);
        await Assert.That(result.OtherMap!.Value.TargetDomain).IsEqualTo(new Bounds2d(.25, .25, 1.25, .75));
    }

    [Test]
    [Arguments("cylinder-rounded-crossing-endpoint", .4, SurfaceSeamDirections.U)]
    [Arguments("cylinder-rounded-single-copy", -.3, SurfaceSeamDirections.None)]
    public async Task Should_match_native_coverage_when_a_period_endpoint_rounds(string key, double end, SurfaceSeamDirections seams)
    {
        var reference = await SolidCoreReference.ReadObservations("coincident_surface_cover",
            "TEDTOOLKIT_COINCIDENT_SURFACE_COVER_REFERENCE");
        var native = reference[key];
        var full = SurfaceSplineForm.Create(Cylinder, new(0, 0, Math.Tau, 1));
        var window = new Bounds2d(-.7, .5, end, 1.5);
        var other = LiftedCylinder().Extract(window);
        await Assert.That(ExactVectorAlignment.HasExactOffset(window.Min.X, window.Min.X + 4, 4)).IsFalse();
        var result = full.Spline.CoverCoincidentSurface(other, Tolerance, allowWrappedSeams: seams != SurfaceSeamDirections.None);
        await Assert.That(result.Status == CoincidentSurfaceCoverStatus.Covered).IsEqualTo(native[0] == 1);
        await Assert.That(result.CrossedSeams).IsEqualTo(seams);
        await Assert.That(result.HasRoundedPeriodEndpoints).IsTrue();
        await Assert.That(result.OtherMap!.Value.TargetDomain).IsEqualTo(window);
        await Assert.That(result.MaximumGap!.Value).IsLessThan(1e-9);
        await Assert.That(result.Surface!.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(0, 0, native[4] / 90, 1.5));
        var nativeCenter = full.ToSplineParameters(new((native[6] + native[8]) * Math.PI / 360, .5 * (native[7] + native[9])));
        var point = result.Surface.Evaluate(nativeCenter.X, nativeCenter.Y);
        await Assert.That(point.OffsetFrom(new(native[14], native[15], native[16])).Length).IsLessThan(1e-10);
        await CheckLiftedPoints(result, other);
        if (seams != SurfaceSeamDirections.None)
            await Assert.That(full.Spline.CoverCoincidentSurface(other, Tolerance, allowWrappedSeams: false).Status)
                .IsEqualTo(CoincidentSurfaceCoverStatus.NotProved);
    }

    [Test]
    public async Task Should_cut_at_the_canonical_representative_of_an_unrepresentable_lifted_seam()
    {
        var origin = Math.ScaleB(1, -50);
        var full = SurfaceSplineForm.Create(Cylinder, new(0, 0, Math.Tau, 1)).Spline.Reparameterize(new(origin, 0, 4 + origin, 1));
        var patch = LiftedCylinder().Reparameterize(new(7 + origin, .5, 9, 1.5));
        await Assert.That(ExactVectorAlignment.HasExactOffset(4 + origin, 8 + origin, 4)).IsFalse();
        var result = full.CoverCoincidentSurface(patch, Tolerance);
        await Assert.That(result.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        await Assert.That(result.CrossedSeams).IsEqualTo(SurfaceSeamDirections.U);
        await Assert.That(result.HasRoundedPeriodEndpoints).IsTrue();
        await Assert.That(result.MaximumGap!.Value).IsLessThan(1e-9);
        await CheckLiftedPoints(result, patch);
    }

    private static async Task CheckLiftedPoints(CoincidentSurfaceCover result, BSplineSurface source)
    {
        var lifted = new PeriodicSplineSurface3d(result.Surface!).WithPeriodicAxes(periodicU: true, periodicV: false);
        var map = result.OtherMap!.Value;
        foreach (var fraction in new[] { 0d, .1, .25, .5, .75, .9, 1d })
        {
            var u = map.SourceDomain.U.Evaluate(fraction);
            var target = map.Map(new(u, 1));
            await Assert.That(lifted.Evaluate(target.X, target.Y).OffsetFrom(source.Evaluate(u, 1)).Length).IsLessThan(1e-11);
        }
    }

    internal static BSplineSurface LiftedCylinder() =>
        SurfaceSplineForm.Create(Cylinder, new(3 * Quarter, .5, 5 * Quarter, 1.5)).Spline.Reparameterize(new(-1, .5, 1, 1.5));

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_remove_the_old_connection_and_recut_at_the_covering_surface_seam(bool transpose)
    {
        var full = SurfaceSplineForm.Create(Cylinder, new(0, 0, Math.Tau, 1)).Spline;
        var arc = SurfaceSplineForm.Create(Cylinder, new(3 * Quarter, 0, 5 * Quarter, 1)).Spline;
        var domain = new Bounds2d(2, 0, 3, 1);
        if (transpose)
        {
            full = full.SwapUV();
            arc = arc.SwapUV();
            domain = domain.Transpose();
        }

        var sheet = BrepPrimitives.CreateRectangularSplineSheet(full.Extract(domain), null);
        var firstFace = new BrepFace(full, [new(0)], false, modeledDomain: domain);
        var first = new Brep(sheet.Vertices.ToArray(), sheet.Edges.ToArray(), sheet.Loops.ToArray(),
            [firstFace], sheet.Shells.ToArray(), sheet.Regions.ToArray());
        var second = BrepPrimitives.CreateRectangularSplineSheet(arc, null);
        var sewn = BrepStitcher.IntoShell([first, second], Tolerance).Body;
        var shared = SharedEdge(sewn);
        await Assert.That(sewn.GetEdge(shared).Curve.Evaluate(.5).Y).IsEqualTo(-2).Within(1e-10);
        var record = BrepConverter.ToRecordWithRadialUses(sewn);
        var merged = BrepOperations.MergeFaces(record);
        merged.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(merged, validateTopology: true);
        await Assert.That(restored.Faces.Length).IsEqualTo(2);
        var seam = SharedEdge(restored);
        var edge = restored.GetEdge(seam);
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Midpoint).X).IsEqualTo(2).Within(1e-10);
        await Assert.That(restored.GetEdgeLength(seam)).IsEqualTo(1).Within(1e-10);
        await Assert.That(restored.GetFaceArea(new(0)) + restored.GetFaceArea(new(1))).IsEqualTo(3 * Math.PI).Within(2e-7);
        var retained = BrepConverter.ToKernel(BrepOperations.MergeFaces(record, [shared]));
        var kept = retained.GetEdge(SharedEdge(retained));
        await Assert.That(kept.Curve.Evaluate(kept.Interval.Midpoint).Y).IsEqualTo(-2).Within(1e-10);
    }

    private static BrepEdgeId SharedEdge(Brep body) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(edge => body.GetRadialEdgeUses(edge).Length == 2);
}
