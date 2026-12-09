using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceMorphBodyTests
{
    private static readonly PlanarSurface3d Base = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly BSplineSurface Target = new(2, 1,
        [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1), new(1, 1, 1)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);

    [Test]
    public async Task Should_refit_a_closed_portable_body_with_shared_edges_and_unchanged_uv_trims()
    {
        const double scale = .15;
        const double tolerance = .002;
        var source = BrepPrimitives.CreateBox(default, .24, .30, .37).Translate(new(.22, .26, .1));
        var domain = new Bounds2d(0, 0, 1, 1);
        var map = new SurfaceMorphMap(Base, domain, Target, domain,
            new(OffsetMode: SurfaceMorphOffsetMode.Translate, Scale: scale));
        await Assert.That(source.TryMorphAffine(map, out _)).IsFalse();
        await Assert.That(BrepOperations.TryMorph(BrepConverter.ToRecord(source), map, tolerance, out var record)).IsTrue();
        var body = BrepConverter.ToKernel(record!);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(body.Edges.Length).IsEqualTo(source.Edges.Length);
        await Assert.That(body.Loops.Length).IsEqualTo(source.Loops.Length);
        await Assert.That(body.Vertices.Length).IsEqualTo(source.Vertices.Length);
        for (var i = 0; i < body.Vertices.Length; i++)
        {
            var point = source.Vertices[i].Point;
            var expected = new Point3d(point.X, point.Y, point.Z + scale * point.X * point.X);
            await Assert.That(body.Vertices[i].Point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-12);
        }

        for (var i = 0; i < body.Faces.Length; i++)
        {
            var before = source.Faces[i];
            var after = body.Faces[i];
            await Assert.That(after.Loops.ToArray()).IsEquivalentTo(before.Loops.ToArray());
            await Assert.That(after.Surface.ActiveSurfaceBounds).IsEqualTo(before.Surface.ActiveSurfaceBounds);
            var uv = before.Surface.ActiveSurfaceBounds.Midpoint;
            var point = before.Surface.Evaluate(uv.X, uv.Y);
            var expected = new Point3d(point.X, point.Y, point.Z + scale * point.X * point.X);
            await Assert.That(after.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(expected).Length).IsLessThanOrEqualTo(tolerance / 4);
        }

        await Assert.That(body.GetVolume()).IsEqualTo(.24 * .30 * .37).Within(.00015);
    }

    /// <summary>Preserves the pinned SolidCore interior bump which vanishes on every initial sampling line.</summary>
    [Test]
    public async Task Should_morph_the_whole_planar_sheet_without_missing_a_cell_interior_bump()
    {
        double[] knots = [0, 0, 0, 0, .0625, .125, .1875, .25, .5, .75, 1, 1, 1, 1];
        var count = knots.Length - 4;
        var greville = Enumerable.Range(0, count).Select(i => (knots[i + 1] + knots[i + 2] + knots[i + 3]) * 10 / 3).ToArray();
        var controls = new Point3d[count * count];
        for (var u = 0; u < count; u++)
        for (var v = 0; v < count; v++)
            controls[u * count + v] = new(greville[u], greville[v], u == 3 && v == 3 ? 4 : 0);
        var target = new BSplineSurface(3, 3, controls, knots, knots);
        var flat = CreateFlatSheetChart();
        var domain = new Bounds2d(0, 0, 1, 1);
        var map = CreateSheetMap(target);
        const double tolerance = .01;
        await Assert.That(map.TryMapPoint(new(1.25, 1.25, 0), out var peak)).IsTrue();
        await Assert.That(peak.Z).IsEqualTo(16d / 9).Within(1e-12);
        await Assert.That(map.TryMapPoint(new(2.5, 2.5, 0), out var grid)).IsTrue();
        await Assert.That(grid.Z).IsEqualTo(0);

        await Assert.That(map.TryRefitSurface(flat, domain, tolerance / 4, out var fitted, out var deviation)).IsTrue();
        await Assert.That(deviation).IsLessThanOrEqualTo(tolerance / 4);
        await Assert.That(fitted!.Evaluate(.125, .125).Z).IsEqualTo(peak.Z).Within(tolerance / 4);

        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSurfaceSheet(flat, tolerance: 1e-6));
        await Assert.That(BrepOperations.TryMorph(source, map, tolerance, out var record)).IsTrue();
        record!.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var check = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(check.IsValid).IsTrue().Because(string.Join(" | ", check.Findings));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 4, 4));
        await Assert.That(JsonSerializer.Serialize(record.Loops)).IsEqualTo(JsonSerializer.Serialize(source.Loops));
        var result = body.GetFace(new(0)).Surface;
        await Assert.That(result.ActiveSurfaceBounds).IsEqualTo(domain);
        await Assert.That(result.Evaluate(.125, .125).Z).IsEqualTo(peak.Z).Within(tolerance);
        await Assert.That(result.Evaluate(.25, .25).Z).IsEqualTo(0).Within(1e-12);
        for (var i = 0; i < body.Edges.Length; i++)
        {
            await Assert.That(body.TryBoundEdgeTrimGap(new(i), 1e-8, out var gap)).IsTrue();
            await Assert.That(gap).IsLessThanOrEqualTo(1e-8);
        }
    }

    /// <summary>Refuses to publish a sheet with a folded target projection.</summary>
    [Test]
    public async Task Should_refuse_a_folded_target_chart_for_the_whole_rectangular_sheet()
    {
        var folded = new BSplineSurface(2, 1,
            [default, new(0, 10, 0), new(-6, 0, 1), new(-6, 10, 1), new(10, 0, 0), new(10, 10, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(CreateFlatSheetChart(), tolerance: 1e-6);
        var source = BrepConverter.ToRecordWithRadialUses(sheet);
        await Assert.That(sheet.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(BrepOperations.TryMorph(source, CreateSheetMap(folded), .01, out var result)).IsFalse();
        await Assert.That(result).IsNull();
    }

    /// <summary>Does not certify exact chart reuse when subtracting a huge base coordinate loses the mapped endpoint.</summary>
    [Test]
    public async Task Should_respect_the_refit_tolerance_at_a_large_coordinate_morph_endpoint()
    {
        var far = Math.ScaleB(1, 60);
        var chart = new Bounds2d(0, 0, 1, 1);
        var flat = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(far, 0, 0), new(far, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var target = new BSplineSurface(1, 1, [new(-far, 0, 0), new(-far, 1, 0), new(1, 0, 0), new(1, 1, 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var map = new SurfaceMorphMap(Base, new(0, 0, far, 1), target, chart, new(OffsetMode: SurfaceMorphOffsetMode.Translate));
        const double tolerance = .01;
        await Assert.That(map.TryMapPoint(new(far, 0, 0), out var publicPoint)).IsTrue();
        await Assert.That(publicPoint.X).IsEqualTo(0);
        var accepted = map.TryRefitSurface(flat, chart, tolerance, out var fitted, out var bound);
        if (accepted)
        {
            await Assert.That(bound).IsLessThanOrEqualTo(tolerance);
            await Assert.That(Math.Abs(fitted!.Evaluate(1, 0).X - publicPoint.X)).IsLessThanOrEqualTo(tolerance);
        }
        else
        {
            await Assert.That(fitted).IsNull();
        }
    }

    /// <summary>Refuses chart reuse when the public point map would overflow while forming the translation.</summary>
    [Test]
    public async Task Should_refuse_direct_refit_when_the_point_morph_displacement_overflows()
    {
        var far = Math.ScaleB(1, 1023);
        var chart = new Bounds2d(0, 0, 1, 1);
        var plane = new PlanarSurface3d(new(0, 0, far), new(1, 0, 0), new(0, 1, 0));
        double[] knots = [0, 0, 1, 1];
        var flat = new BSplineSurface(1, 1, [new(0, 0, far), new(0, 1, far), new(1, 0, far), new(1, 1, far)], knots, knots);
        var target = new BSplineSurface(1, 1, [new(0, 0, -far), new(0, 1, -far), new(1, 0, -far), new(1, 1, -far)], knots, knots);
        var map = new SurfaceMorphMap(plane, chart, target, chart, new(OffsetMode: SurfaceMorphOffsetMode.Translate));
        await Assert.That(map.TryMapPoint(new(.5, .5, far), out _)).IsFalse();
        await Assert.That(map.TryRefitSurface(flat, chart, 1e300, out var fitted, out _)).IsFalse();
        await Assert.That(fitted).IsNull();
    }

    private static SurfaceMorphMap CreateSheetMap(BSplineSurface target) => new(Base, new Bounds2d(0, 0, 10, 10),
        target, new Bounds2d(0, 0, 1, 1), new(OffsetMode: SurfaceMorphOffsetMode.Translate));

    private static BSplineSurface CreateFlatSheetChart() => new(1, 1,
        [default, new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);

    [Test]
    public async Task Should_refuse_a_nonlinear_body_morph_when_the_source_projection_can_clamp()
    {
        var source = BrepPrimitives.CreateBox(default, .24, .30, .37).Translate(new(.22, .26, .1));
        var map = new SurfaceMorphMap(Base, new(.4, 0, 1, 1), Target, new(0, 0, 1, 1),
            new(OffsetMode: SurfaceMorphOffsetMode.Translate));
        await Assert.That(source.TryMorph(map, .002, out var body)).IsFalse();
        await Assert.That(body).IsNull();
        await Assert.That(source.IsManifoldSolid).IsTrue();
    }
}
