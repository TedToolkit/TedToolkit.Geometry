using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class UvTrimTests
{
    /// <summary>Verifies typed UV trims retain chart direction and match the geometry, measures, and mesh of legacy trims.</summary>
    [Test]
    public async Task Should_exchange_and_use_typed_trims_on_a_closed_box()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var legacy = BrepConverter.ToRecord(source);
        var withUv = legacy with
        {
            Loops = [.. legacy.Loops.Select((loop, index) => loop with
            {
                Trims = [.. loop.Trims.Select(trim => trim with
                {
                    ParameterCurve = ToUv((SegmentRecord)trim.ParameterCurve, homogeneous: index % 2 != 0)
                })],
            })],
        };
        var json = JsonSerializer.Serialize(withUv);
        var restored = JsonSerializer.Deserialize<BrepRecord>(json)!;
        var body = BrepConverter.ToKernel(restored);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        for (var index = 0; index < body.Faces.Length; index++)
        {
            var face = new BrepFaceId(index);
            var loop = body.GetFace(face).Loops[0];
            var forward = body.GetLoopTrim(new(face, false), loop, 0);
            var backward = body.GetLoopTrim(new(face, true), loop, 3);
            await Assert.That(forward.UvCurve is BSplineCurve2d or HomogeneousBSplineCurve2d).IsTrue();
            await Assert.That(body.GetLoopEdgeUse(new(face, false), loop, 0).UvCurve).IsEqualTo(forward.UvCurve);
            var expect = source.EvaluateParameterTrim(source.GetLoopTrim(new(face, false), loop, 0), .25);
            await Assert.That(body.EvaluateParameterTrim(forward, .25)).IsEqualTo(expect);
            await Assert.That(body.EvaluateParameterTrim(backward, .75)).IsEqualTo(expect);
        }

        var measurements = BrepOperations.Measure(restored);
        await GeometryAssert.Close(measurements.Volume, 24, "closed box volume");
        await GeometryAssert.Close(measurements.SurfaceArea, 52, "closed box area");
        var oldMesh = BrepTessellator.Tessellate(legacy);
        var newMesh = BrepTessellator.Tessellate(restored);
        await Assert.That(newMesh.Triangles.Length).IsEqualTo(12);
        await Assert.That(newMesh.Vertices.AsSpan().SequenceEqual(oldMesh.Vertices.AsSpan())).IsTrue();
        await Assert.That(newMesh.Triangles.AsSpan().SequenceEqual(oldMesh.Triangles.AsSpan())).IsTrue();
        for (var edge = 0; edge < newMesh.EdgeVertices.Length; edge++)
            await Assert.That(newMesh.EdgeVertices[edge].AsSpan().SequenceEqual(oldMesh.EdgeVertices[edge].AsSpan())).IsTrue();

        var spatialEdge = restored.Edges[0] with { Curve = restored.Loops[0].Trims[0].ParameterCurve };
        var invalid = restored with { Edges = restored.Edges.SetItem(0, spatialEdge) };
        Func<Brep> import = () => BrepConverter.ToKernel(invalid);
        await Assert.That(import).Throws<ArgumentException>();
    }

    private static UvCurveRecord ToUv(SegmentRecord segment, bool homogeneous)
    {
        if (homogeneous)
            return new HomogeneousSplineCurve2dRecord(1,
                [new(new(2 * segment.Start.X, 2 * segment.Start.Y), 2), new(new(2 * segment.End.X, 2 * segment.End.Y), 2)],
                [0, 0, 1, 1]);
        return new SplineCurve2dRecord(1, [new(segment.Start.X, segment.Start.Y), new(segment.End.X, segment.End.Y)], [0, 0, 1, 1]);
    }
}
