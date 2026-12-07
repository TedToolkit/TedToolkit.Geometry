using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class ModelSpaceSurfaceTrimTests
{
    private const string Fixture = "model_space_surface_trims";
    private const string Reference = "TEDTOOLKIT_MODEL_SPACE_SURFACE_TRIMS_REFERENCE";
    private static readonly SplineSurfaceRecord Support = new(1, 1,
        [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 2)], [0, 0, 1, 1], [0, 0, 1, 1], []);

    [Test]
    [Arguments("outer", false)]
    [Arguments("holed", true)]
    public async Task Should_trim_the_original_spline_support_with_spatial_loops(string name, bool hole)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[$"{name}-inserted"];
        var outer = Loop([(0.1, 0.15), (0.9, 0.15), (0.9, 0.85), (0.1, 0.85)]);
        var inner = Loop([(0.35, 0.35), (0.35, 0.65), (0.65, 0.65), (0.65, 0.35)]);
        var record = hole ? BrepOperations.CreateTrimmedSurfaceSheet(Support, [outer, inner])
            : BrepOperations.CreateTrimmedSurfaceSheet(Support, [outer]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.GetFace(new(0)).Loops.Length).IsEqualTo(hole ? 2 : 1);
        await Assert.That(body.GetFace(new(0)).Surface.Evaluate(.5, .5).Z).IsEqualTo(.5).Within(1e-12);
        await Assert.That(body.ClassifyFaceUv(new(0), new(.5, .5)).Location)
            .IsEqualTo(hole ? BrepFacePointLocation.Outside : BrepFacePointLocation.Interior);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[6]).Within(2e-6);
        var validity = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validity.IsValid).IsTrue().Because(string.Join(", ", validity.Findings.ToArray()));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02) { RefineSurfaceInterior = true });
        await Assert.That(mesh.GetFacesWithTriangles(1).Single()).IsTrue();
    }

    [Test]
    public async Task Should_refuse_a_boundary_that_has_no_uv_lift_within_the_requested_tolerance()
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))["off-support"];
        await Assert.That(native[0]).IsEqualTo(0d);
        await Assert.That(native[1]).IsGreaterThan(.01);
        var loops = Loop([(0.1, 0.15), (0.9, 0.15), (0.9, 0.85), (0.1, 0.85)], lift: .2);
        await Assert.That(() => BrepOperations.CreateTrimmedSurfaceSheet(Support, [loops])).Throws<ArgumentException>();
    }

    [Test]
    [Arguments("keep", ProjectedTrimMode.KeepReferenceSide)]
    [Arguments("remove", ProjectedTrimMode.RemoveReferenceSide)]
    [Arguments("split", ProjectedTrimMode.Split)]
    public async Task Should_project_and_trim_a_curved_surface_started_from_its_natural_rectangle(string name, ProjectedTrimMode mode)
    {
        var native = (await SolidCoreReference.ReadObservations("projected_surface", "TEDTOOLKIT_PROJECTED_SURFACE_REFERENCE"))[name];
        var surface = (BSplineSurface)SurfaceConverter.ToKernel(Support);
        var sheet = BrepPrimitives.CreateSurfaceSheet(surface);
        var cutter = new LineSegment3d(new(-1, .4, 3), new(2, .4, 3));
        var result = BrepOperations.ProjectAndTrim(BrepConverter.ToRecordWithRadialUses(sheet),
            CurveConverter.ToRecord(cutter), new(0, 0, 1), new(.5, .2, 1), mode);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(Enumerable.Range(0, body.Edges.Length).Count(i => body.IsLaminaEdge(new(i)))).IsEqualTo((int)native[3]);
        var divider = body.Edges.ToArray().Single(edge =>
        {
            var p = edge.Curve.Evaluate(edge.Interval.Min);
            var q = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            return Math.Abs(p.Y - .4) < 1e-8 && Math.Abs(q.Y - .4) < 1e-8;
        });
        var a = divider.Curve.Evaluate(divider.Interval.Min);
        var b = divider.Curve.Evaluate(divider.Interval.Max, SplineKnotSide.Left);
        await Assert.That(b.OffsetFrom(a).Length).IsEqualTo(native[4]).Within(1e-8);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[5]).Within(2e-6);
        var validity = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validity.IsValid).IsTrue().Because(string.Join(", ", validity.Findings.ToArray()));
        if (mode == ProjectedTrimMode.Split)
            await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(sheet.GetSurfaceArea(1e-8)).Within(2e-6);
    }

    private static ImmutableArray<CurveRecord> Loop((double U, double V)[] vertices, double lift = 0)
    {
        var points = vertices.Select(p => new Point3d(p.U, p.V, 2 * p.U * p.V + lift)).ToArray();
        return [.. Enumerable.Range(0, points.Length)
            .Select(i => CurveConverter.ToRecord(new LineSegment3d(points[i], points[(i + 1) % points.Length])))];
    }
}
