using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeFixedConeApexTests
{
    /// <summary>Closes the native drill tip with its original apex and fixed rim samples.</summary>
    [Test]
    [Arguments(127)]
    [Arguments(128)]
    public async Task Should_keep_the_native_drill_apex_in_the_fixed_segment_mesh(int segments)
    {
        const string fixture = "box_with_drill_hole_r3_depth_10.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("D8491994F6D4BEF3F019653EC714F03365D328579A8253FF3439008AEF315CF2");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = JsonDocument.Parse(gzip);
        var record = BrepConverter.FromSolidCoreRecord(archive.RootElement);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((8, 16, 11));
        var mesh = BrepTessellator.TessellateAll(record, curvedEdgeSegments: segments);
        var measures = HollowCylinderTests.MeasureMesh(mesh);

        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((0, 0, 2));
        await Assert.That(measures.Volume).IsEqualTo(35700.267727417806).Within(3);
        await Assert.That(measures.Area).IsEqualTo(7993.207007524196).Within(.5);
        var apex = record.Vertices[10].Point;
        await Assert.That(mesh.Vertices.Count(point => point == apex)).IsEqualTo(1);
        var seam = mesh.EdgeVertices[13];
        await Assert.That(seam.Length).IsEqualTo(2);
        var rim = mesh.EdgeVertices[14];
        await Assert.That(rim.Length).IsEqualTo(segments + 1);
        await Assert.That(rim[0]).IsEqualTo(rim[^1]);
        await Assert.That(seam[0]).IsEqualTo(rim[0]);
        await Assert.That(mesh.Vertices[seam[1]]).IsEqualTo(apex);
        await Assert.That(rim.Distinct().Count()).IsEqualTo(segments);
        await Assert.That(mesh.Triangles.Count(triangle => triangle.Face == 6)).IsEqualTo(segments);

        var carrier = BrepConverter.ToKernel(record, validateTopology: true).GetEdge(new(14));
        var departure = 0d;
        for (var i = 0; i < rim.Length; i++)
        {
            var held = mesh.Vertices[rim[i]];
            var expected = carrier.Curve.Evaluate(carrier.Interval.Evaluate(i / (double)segments),
                i == segments ? SplineKnotSide.Left : SplineKnotSide.Right);
            departure = Math.Max(departure, expected.OffsetFrom(new Point3d(held.X, held.Y, held.Z)).Length);
        }
        await Assert.That(departure).IsLessThanOrEqualTo(1e-10);
    }
}
