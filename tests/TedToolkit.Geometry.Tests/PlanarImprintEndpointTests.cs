using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarImprintEndpointTests
{
    [Test]
    [Arguments("wall")]
    [Arguments("floor first")]
    [Arguments("wall first")]
    public async Task Splitting_zero_tolerance_sheets_reuses_boundary_curve_endpoints(string order)
    {
        var wall = BrepPrimitives.CreateSurfaceSheet(BSplineSurface.CreateBilinear(
            new(5, 0, -5), new(5, 0, 5), new(5, 10, -5), new(5, 10, 5)));
        var floor = BrepPrimitives.CreateSurfaceSheet(BSplineSurface.CreateBilinear(
            new(0, 0, 0), new(10, 0, 0), new(0, 10, 0), new(10, 10, 0)));
        var source = order == "wall" ? wall : BrepStitcher.Gather([floor, wall]);
        var body = source;
        if (order == "floor first")
            body = await Cut(body, new(0), vertical: false);
        var wallFace = order == "wall" ? 0 : order == "wall first" ? 1 : 2;
        body = await Cut(body, new(wallFace), vertical: true);
        if (order == "wall first")
            body = await Cut(body, new(0), vertical: false);
        await Assert.That(source.Faces.Length).IsEqualTo(order == "wall" ? 1 : 2);
        await Assert.That(body.Faces.Length).IsEqualTo(order == "wall" ? 2 : 4);
    }

    [Test]
    public async Task A_partition_through_a_toleranced_corner_stays_on_the_plane()
    {
        var sheet = BrepPrimitives.CreateSurfaceSheet(BSplineSurface.CreateBilinear(
            new(0, 0, 0), new(10, 0, 0), new(0, 10, 0), new(10, 10, 0)));
        var record = BrepConverter.ToRecordWithRadialUses(sheet);
        var index = Enumerable.Range(0, record.Vertices.Length)
            .Single(i => record.Vertices[i].Point == new Coordinate3(0, 0, 0));
        var displaced = record.Vertices[index] with { Point = new(0, 0, .001), Tolerance = .01 };
        var source = BrepConverter.ToKernel(record with { Vertices = record.Vertices.SetItem(index, displaced) }, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var diagonal = new LineSegment3d(new(-1, -1, 0), new(11, 11, 0));
        var (result, regions) = source.SplitFaceByCurves(new(0), [diagonal], .01)!.Value;
        await Assert.That(regions.Length).IsEqualTo(2);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var seamId = result.GetFaceEdgeIds(regions[0].Face).Intersect(result.GetFaceEdgeIds(regions[1].Face)).Single();
        var seam = result.GetEdge(seamId);
        var endpoints = new[] { result.GetVertex(seam.StartVertex!.Value), result.GetVertex(seam.EndVertex!.Value) };
        await Assert.That(endpoints.Single(v => v.Tolerance > 0).Point).IsEqualTo(new Point3d(0, 0, .001));
        foreach (var fraction in new[] { 0d, .5, 1d })
        {
            var point = seam.Curve.Evaluate(seam.Interval.Evaluate(fraction));
            await Assert.That(point.X).IsEqualTo(point.Y);
            await Assert.That(point.Z).IsEqualTo(0d);
        }
    }

    private static async Task<Brep> Cut(Brep body, BrepFaceId support, bool vertical)
    {
        var x = vertical ? 5 : 3;
        var z = vertical ? 2 : 0;
        var cutter = new LineSegment3d(new(x, -5, z), new(x, 15, z));
        var (result, regions) = body.SplitFaceByCurves(support, [cutter], .01)!.Value;
        await Assert.That(regions.Length).IsEqualTo(2);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var edgeId = restored.GetFaceEdgeIds(regions[0].Face).Intersect(restored.GetFaceEdgeIds(regions[1].Face)).Single();
        var edge = restored.GetEdge(edgeId);
        await Assert.That(edge.Tolerance).IsEqualTo(0d);
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Min)).IsEqualTo(restored.GetVertex(edge.StartVertex!.Value).Point);
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Max)).IsEqualTo(restored.GetVertex(edge.EndVertex!.Value).Point);
        foreach (var use in restored.GetRadialEdgeUses(edgeId).ToArray())
        {
            var face = restored.GetFace(use.Face);
            var uv = restored.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve!;
            foreach (var fraction in new[] { 0d, .5, 1d })
            {
                var p = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                var q = uv.Evaluate(double.Lerp(uv.DomainStart, uv.DomainEnd, fraction));
                await Assert.That(Math.Abs(p.X - x) + Math.Abs(p.Z - z)).IsLessThan(1e-12);
                await Assert.That(face.Surface!.Evaluate(q.X, q.Y).OffsetFrom(p).Length).IsLessThan(1e-12);
            }
        }
        return restored;
    }
}
