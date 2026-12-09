using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeFixedCrossHoleCylinderTests
{
    /// <summary>Keeps the fixed traces of the native transverse bore on both faces of its closed mesh.</summary>
    [Test]
    public async Task Should_keep_the_native_cross_hole_open_and_share_its_fixed_rim_samples()
    {
        const int segments = 128;
        const string name = "cylinder_with_cross_hole.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("0843E7AF61078BE44AB3EC031D966562A4512A276C7CD07143B8944D795B0FE3");
        using var stream = new MemoryStream(bytes);
        using var gzip = new GZipStream(stream, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(gzip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var mesh = BrepTessellator.TessellateAll(record, curvedEdgeSegments: segments);

        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((0, 0, 0));
        // The transverse R1 bore cuts between 2π√3 and 4π from the R2 × 6 pin.
        await Assert.That(measures.Volume).IsGreaterThan(20 * Math.PI);
        await Assert.That(measures.Volume).IsLessThan((24 - 2 * Math.Sqrt(3)) * Math.PI);

        var directed = new Dictionary<(int A, int B, int Face), int>();
        foreach (var triangle in mesh.Triangles)
        {
            Add(triangle.A, triangle.B, triangle.Face);
            Add(triangle.B, triangle.C, triangle.Face);
            Add(triangle.C, triangle.A, triangle.Face);
        }
        foreach (var edgeId in new[] { 3, 4 })
        {
            var edge = body.GetEdge(new(edgeId));
            var rim = mesh.EdgeVertices[edgeId];
            await Assert.That(rim.Length).IsEqualTo(segments + 1);
            await Assert.That(rim[0]).IsEqualTo(rim[^1]);
            await Assert.That(rim.Distinct().Count()).IsEqualTo(segments);
            var incidence = true;
            var lift = 0d;
            for (var i = 0; i < rim.Length; i++)
            {
                var at = mesh.Vertices[rim[i]];
                var expected = edge.Curve.Evaluate(edge.Interval.Evaluate(i / (double)segments),
                    i == segments ? SplineKnotSide.Left : SplineKnotSide.Right);
                lift = Math.Max(lift, expected.OffsetFrom(new Point3d(at.X, at.Y, at.Z)).Length);
                if (i == 0)
                    continue;
                var a = rim[i - 1];
                var b = rim[i];
                var outer = directed.GetValueOrDefault((a, b, 0)) - directed.GetValueOrDefault((b, a, 0));
                var bore = directed.GetValueOrDefault((a, b, 3)) - directed.GetValueOrDefault((b, a, 3));
                incidence &= Math.Abs(outer) == 1 && outer + bore == 0;
            }
            await Assert.That(lift).IsLessThanOrEqualTo(1e-6 + edge.Tolerance);
            await Assert.That(incidence).IsTrue();
        }

        void Add(int a, int b, int face)
        {
            var key = (a, b, face);
            directed[key] = directed.GetValueOrDefault(key) + 1;
        }
    }
}
