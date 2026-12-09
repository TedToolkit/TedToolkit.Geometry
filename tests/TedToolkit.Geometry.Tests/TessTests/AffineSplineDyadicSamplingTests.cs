using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AffineSplineDyadicSamplingTests
{
    /// <summary>Preserves established line spacing for affine edges without native carrier provenance.</summary>
    [Test]
    [Arguments(false, false, false)]
    [Arguments(true, false, false)]
    [Arguments(true, true, false)]
    [Arguments(true, false, true)]
    public async Task Should_preserve_shared_line_spacing_for_unmarked_affine_records(bool spline, bool lineLabel, bool nonunitClock)
    {
        // The dimensions and edge placement follow the native box_10x6x4 fixture.
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4));
        var edgeId = Enumerable.Range(0, record.Edges.Length).Single(index =>
        {
            var candidate = record.Edges[index];
            var start = record.Vertices[candidate.StartVertex!.Value].Point;
            var end = record.Vertices[candidate.EndVertex!.Value].Point;
            return start.Y == 0 && end.Y == 0 && start.Z == 4 && end.Z == 4;
        });
        var edge = record.Edges[edgeId];
        var first = record.Vertices[edge.StartVertex!.Value].Point;
        var last = record.Vertices[edge.EndVertex!.Value].Point;
        await Assert.That(edge.Curve).IsTypeOf<SegmentRecord>();
        await Assert.That(edge.Start).IsEqualTo(0d);
        await Assert.That(edge.End).IsEqualTo(1d);
        var endParameter = nonunitClock ? 10d : 1d;
        if (lineLabel)
            record = record with { Edges = record.Edges.SetItem(edgeId, BrepConverter.WithAnalyticEdgeForm(edge)) };
        else if (spline)
        {
            record = record with
            {
                Edges = record.Edges.SetItem(edgeId, edge with
                {
                    Curve = new SplineCurveRecord(1, [first, last], [0, 0, endParameter, endParameter], []),
                    CurveLabel = null,
                    End = endParameter,
                }),
            };
        }
        if (nonunitClock)
        {
            // Older portable records retain the modeled clock without a native carrier mark.
            record = record with
            {
                Loops = [.. record.Loops.Select(loop => loop with
                {
                    Trims = [.. loop.Trims.Select(trim => trim.Edge == edgeId ? RetimeLineTrim(trim, endParameter) : trim)],
                })],
            };
        }

        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Edges.All(candidate => candidate.NativeCarrier is null)).IsTrue();
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var adopted = body.GetEdge(new(edgeId));
        await Assert.That(adopted.Curve is BSplineCurve).IsEqualTo(spline);
        await Assert.That(adopted.CurveLabel is LineSegment3d).IsEqualTo(lineLabel);
        await Assert.That(adopted.Interval).IsEqualTo(new ParameterInterval(0, endParameter));
        var incidentFaces = body.GetRadialEdgeUses(new(edgeId)).ToArray().Select(use => use.Face.Index).Distinct().Order().ToArray();
        await Assert.That(incidentFaces.Length).IsEqualTo(2);
        var options = new BrepTessellationOptions(.01, maximumEdgeLength: 4);
        var direct = BrepTessellator.Tessellate(record, options);
        var prepared = BrepTessellator.Prepare(record, options).Evaluate();
        var expected = new[] { 0d, 10d / 3, 20d / 3, 10 };
        if (first.X > last.X)
            Array.Reverse(expected);
        foreach (var mesh in new[] { direct, prepared })
        {
            await CheckStations(mesh, edgeId, expected, keepAdditionalStations: false);
            await CheckBoundary(mesh, edgeId, incidentFaces, first, last);
        }
        await Assert.That(direct.Vertices.SequenceEqual(prepared.Vertices)).IsTrue();
        await Assert.That(direct.Triangles.SequenceEqual(prepared.Triangles)).IsTrue();
        await Assert.That(direct.EdgeVertices[edgeId].SequenceEqual(prepared.EdgeVertices[edgeId])).IsTrue();

        var quality = new BrepMeshSpecification(.01, maximumSideLength: 4);
        var size = Math.Sqrt(152);
        var directQuality = BrepTessellator.CreateMesh(record, quality, size);
        var preparedQuality = BrepTessellator.PrepareQualityMesh(record, quality, size).Evaluate();
        foreach (var mesh in new[] { directQuality, preparedQuality })
        {
            await CheckStations(mesh, edgeId, expected, keepAdditionalStations: true);
            await CheckBoundary(mesh, edgeId, incidentFaces, first, last);
        }
        await Assert.That(directQuality.Vertices.SequenceEqual(preparedQuality.Vertices)).IsTrue();
        await Assert.That(directQuality.Triangles.SequenceEqual(preparedQuality.Triangles)).IsTrue();
        await Assert.That(directQuality.EdgeVertices[edgeId].SequenceEqual(preparedQuality.EdgeVertices[edgeId])).IsTrue();

        var uniform = BrepTessellator.Tessellate(record, curvedEdgeSegments: 8);
        await Assert.That(uniform.EdgeVertices[edgeId].Select(index => uniform.Vertices[index]).SequenceEqual([first, last])).IsTrue();
    }

    private static TrimRecord RetimeLineTrim(TrimRecord trim, double end)
    {
        if (trim.ParameterCurve is not SegmentRecord segment || trim.ParameterInterval is not null)
            throw new InvalidOperationException("The reference box trim must be a complete segment.");
        return trim with { ParameterCurve = new SplineCurveRecord(1, [segment.Start, segment.End], [0, 0, end, end], []) };
    }

    private static async Task CheckStations(BrepMesh mesh, int edgeId, double[] expected, bool keepAdditionalStations)
    {
        var coordinates = mesh.EdgeVertices[edgeId].Select(index => mesh.Vertices[index].X);
        if (keepAdditionalStations)
            coordinates = coordinates.Where(x => expected.Any(target => Math.Abs(x - target) <= 1e-12));
        var actual = coordinates.ToArray();
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-12);
    }

    private static async Task CheckBoundary(BrepMesh mesh, int edgeId, int[] faces, Coordinate3 first, Coordinate3 last)
    {
        var held = mesh.EdgeVertices[edgeId];
        await Assert.That(mesh.Vertices[held[0]]).IsEqualTo(first);
        await Assert.That(mesh.Vertices[held[^1]]).IsEqualTo(last);
        await Assert.That(held.All(index => mesh.Vertices[index] is { Y: 0, Z: 4 })).IsTrue();
        for (var i = 1; i < held.Length; i++)
        {
            var a = held[i - 1];
            var b = held[i];
            await Assert.That(Math.Abs(mesh.Vertices[a].X - mesh.Vertices[b].X)).IsLessThanOrEqualTo(4 + 1e-12);
            var forward = mesh.Triangles.Where(t => HasDirectedSide(t, a, b)).Select(t => t.Face).ToArray();
            var backward = mesh.Triangles.Where(t => HasDirectedSide(t, b, a)).Select(t => t.Face).ToArray();
            await Assert.That(forward.Length).IsEqualTo(1);
            await Assert.That(backward.Length).IsEqualTo(1);
            await Assert.That(forward.Concat(backward).Order().SequenceEqual(faces)).IsTrue();
        }

        await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();
        await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(248d).Within(1e-9);
        await Assert.That(mesh.GetSignedVolume()).IsEqualTo(240d).Within(1e-9);
    }

    private static bool HasDirectedSide(MeshTriangle triangle, int from, int to) =>
        (triangle.A == from && triangle.B == to) || (triangle.B == from && triangle.C == to) ||
        (triangle.C == from && triangle.A == to);
}
