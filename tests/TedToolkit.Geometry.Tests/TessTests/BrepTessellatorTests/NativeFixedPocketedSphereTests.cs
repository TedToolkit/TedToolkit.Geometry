using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeFixedPocketedSphereTests
{
    /// <summary>Closes the pocketed sphere at its remaining pole and preserves all six held curves.</summary>
    [Test]
    public async Task Should_keep_the_native_spherical_pocket_and_its_fixed_rim_samples()
    {
        const int segments = 128;
        var record = await ReadPocketSphere();
        var stock = BrepConverter.ToKernel(record, validateTopology: true);
        var mesh = BrepTessellator.TessellateAll(record, curvedEdgeSegments: segments);

        await CheckClosedPocket(record, mesh);
        var sides = CountDirectedSides(mesh);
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
    }

    /// <summary>Closes the spherical pocket in chord-only mode while retaining both lifts of the adaptive meridian and all rim samples.</summary>
    [Test]
    public async Task Should_keep_the_adaptive_pocket_and_its_authored_shared_samples()
    {
        var record = await ReadPocketSphere();
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var settings = new BrepTessellationOptions(.01);
        var mesh = BrepTessellator.TessellateAll(record, settings);

        await CheckClosedPocket(record, mesh);
        var sides = CountDirectedSides(mesh);
        await Assert.That(sides.Values.All(side => side.Count == 2 && side.Balance == 0)).IsTrue();
        var boundary = mesh.EdgeVertices.SelectMany(indices => indices).ToHashSet();
        await Assert.That(mesh.Triangles.Any(t => t.Face == 0 && !boundary.Contains(t.A) &&
            !boundary.Contains(t.B) && !boundary.Contains(t.C))).IsTrue();

        for (var index = 0; index <= 5; index++)
        {
            var id = new BrepEdgeId(index);
            var edge = body.GetEdge(id);
            var samples = mesh.EdgeVertices[index];
            var start = body.GetVertex(edge.StartVertex!.Value).Point;
            var end = body.GetVertex(edge.EndVertex!.Value).Point;
            var stations = AdaptiveEdgeSampling.Sample(edge, settings, start, end, double.PositiveInfinity, index,
                linear: false, out var limit);
            await Assert.That(limit.HasValue).IsFalse();
            await Assert.That(stations.Length).IsEqualTo(samples.Length);
            await Assert.That(stations.Select(station => station.Point).SequenceEqual(samples.Select(Held))).IsTrue();

            var owners = 0;
            foreach (var use in body.GetRadialEdgeUses(id).ToArray())
            {
                owners |= 1 << use.Face.Index;
                var face = body.GetFace(use.Face);
                var trim = body.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex) with { IsReversed = false };
                var farthest = 0d;
                for (var i = 0; i < stations.Length; i++)
                {
                    var uv = body.EvaluateParameterTrim(trim, stations[i].Fraction);
                    var lifted = face.Surface.Evaluate(uv.X, uv.Y);
                    farthest = Math.Max(farthest, lifted.OffsetFrom(Held(samples[i])).Length);
                }
                await Assert.That(farthest).IsLessThanOrEqualTo(1e-6 + edge.Tolerance);
            }
            var paired = samples.Zip(samples.Skip(1), (a, b) => sides.GetValueOrDefault(Key(a, b)) == (2, 0, owners));
            await Assert.That(paired.All(matches => matches)).IsTrue();
        }

        Point3d Held(int index)
        {
            var point = mesh.Vertices[index];
            return new(point.X, point.Y, point.Z);
        }
    }

    /// <summary>Refuses the adaptive pocket when the face may use only its sampled boundary.</summary>
    [Test]
    public async Task Should_refuse_the_adaptive_pocket_without_an_interior_budget()
    {
        var record = await ReadPocketSphere();
        var settings = new BrepTessellationOptions(.01) { MaximumInteriorPointsPerFace = 0 };
        var error = await Assert.That(() => BrepTessellator.TessellateAll(record, settings)).Throws<NotSupportedException>();
        await Assert.That(error?.Message).Contains("the pocketed spherical chart cannot certify its held boundary and interior");
    }

    private static async Task CheckClosedPocket(BrepRecord record, BrepMesh mesh)
    {
        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((0, 0, 2));
        // Integrating sqrt(100 - x² - y²) - 5 over [-2,2]² gives the volume removed from the radius-10 sphere.
        await Assert.That(measures.Volume).IsEqualTo(4110.9439021046055).Within(10);
        var pole = mesh.TopologicalVertices[5];
        await Assert.That(pole.HasValue).IsTrue();
        await Assert.That(mesh.EdgeVertices[5][0]).IsEqualTo(pole.GetValueOrDefault());
        await Assert.That(mesh.Vertices.Count(point => point == record.Vertices[5].Point)).IsEqualTo(1);
    }

    private static async Task<BrepRecord> ReadPocketSphere()
    {
        const string fixture = "sphere_r10_with_pocket.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("E859DE208DE3FAF75F833DAA86A46FFA351DCC30B89F273CDABBEC4F52C3F284");
        using var stream = new MemoryStream(bytes);
        using var gzip = new GZipStream(stream, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(json.RootElement);
    }

    private static Dictionary<(int A, int B), (int Count, int Balance, int Owners)> CountDirectedSides(BrepMesh mesh)
    {
        var sides = new Dictionary<(int A, int B), (int Count, int Balance, int Owners)>();
        foreach (var triangle in mesh.Triangles)
        {
            Add(triangle.A, triangle.B, triangle.Face);
            Add(triangle.B, triangle.C, triangle.Face);
            Add(triangle.C, triangle.A, triangle.Face);
        }
        return sides;

        void Add(int a, int b, int face)
        {
            var key = Key(a, b);
            var prior = sides.GetValueOrDefault(key);
            sides[key] = (prior.Count + 1, prior.Balance + (a < b ? 1 : -1), prior.Owners | (1 << face));
        }
    }

    private static (int A, int B) Key(int a, int b) => a < b ? (a, b) : (b, a);
}
