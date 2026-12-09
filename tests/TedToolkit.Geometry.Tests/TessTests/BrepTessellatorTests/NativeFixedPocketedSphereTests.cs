using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeFixedPocketedSphereTests
{
    /// <summary>Closes the pocketed sphere at its remaining pole and preserves all six held curves.</summary>
    [Test]
    public async Task Should_keep_the_native_spherical_pocket_and_its_fixed_rim_samples()
    {
        const int segments = 128;
        const string fixture = "sphere_r10_with_pocket.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("E859DE208DE3FAF75F833DAA86A46FFA351DCC30B89F273CDABBEC4F52C3F284");
        using var stream = new MemoryStream(bytes);
        using var gzip = new GZipStream(stream, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(gzip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement);
        var stock = BrepConverter.ToKernel(record, validateTopology: true);
        var mesh = BrepTessellator.TessellateAll(record, curvedEdgeSegments: segments);

        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((0, 0, 2));
        // Integrating sqrt(100 - x² - y²) - 5 over [-2,2]² gives the volume removed from the radius-10 sphere.
        await Assert.That(measures.Volume).IsEqualTo(4110.9439021046055).Within(10);
        var pole = mesh.TopologicalVertices[5];
        await Assert.That(pole.HasValue).IsTrue();
        await Assert.That(mesh.EdgeVertices[5][0]).IsEqualTo(pole.GetValueOrDefault());
        await Assert.That(mesh.Vertices.Count(point => point == record.Vertices[5].Point)).IsEqualTo(1);

        var sides = new Dictionary<(int A, int B), (int Count, int Balance, int Owners)>();
        foreach (var triangle in mesh.Triangles)
        {
            Add(triangle.A, triangle.B, triangle.Face);
            Add(triangle.B, triangle.C, triangle.Face);
            Add(triangle.C, triangle.A, triangle.Face);
        }
        foreach (var index in Enumerable.Range(0, 6))
        {
            var samples = mesh.EdgeVertices[index];
            var edge = stock.GetEdge(new(index));
            var owners = 0;
            foreach (var use in stock.GetRadialEdgeUses(new(index)))
                owners |= 1 << use.Face.Index;
            await Assert.That(samples.Length).IsEqualTo(segments + 1);
            await Assert.That(samples.Distinct().Count()).IsEqualTo(segments + 1);
            var paired = true;
            var departure = 0d;
            for (var i = 0; i < samples.Length; i++)
            {
                var actual = mesh.Vertices[samples[i]];
                var expected = edge.Curve.Evaluate(edge.Interval.Evaluate(i / (double)segments),
                    i == segments ? SplineKnotSide.Left : SplineKnotSide.Right);
                departure = Math.Max(departure, expected.OffsetFrom(new Point3d(actual.X, actual.Y, actual.Z)).Length);
                if (i > 0)
                    paired &= sides.GetValueOrDefault(Key(samples[i - 1], samples[i])) == (2, 0, owners);
            }
            await Assert.That(departure).IsLessThanOrEqualTo(1e-6 + edge.Tolerance);
            await Assert.That(paired).IsTrue();
        }

        void Add(int a, int b, int face)
        {
            var key = Key(a, b);
            var prior = sides.GetValueOrDefault(key);
            sides[key] = (prior.Count + 1, prior.Balance + (a < b ? 1 : -1), prior.Owners | (1 << face));
        }

        static (int A, int B) Key(int a, int b) => a < b ? (a, b) : (b, a);
    }
}
