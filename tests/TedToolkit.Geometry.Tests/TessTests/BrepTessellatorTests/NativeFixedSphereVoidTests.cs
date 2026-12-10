using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeFixedSphereVoidTests
{
    /// <summary>Meshes the material boundary and keeps the inward spherical void on its original fixed meridian.</summary>
    [Test]
    public async Task Should_keep_the_inward_native_sphere_void_on_its_fixed_meridian()
    {
        const int segments = 128;
        const int cavity = 6;
        const int seamId = 12;
        var record = await ReadSphereVoid();
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 1));
        var mesh = BrepTessellator.TessellateAll(record, curvedEdgeSegments: segments);

        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((0, 0, 4));
        var center = new Point3d(0, 0, 30);
        var sides = new Dictionary<(int A, int B), (int Count, int Balance)>();
        var vertices = new HashSet<int>();
        var triangles = 0;
        var cavityVolume = 0d;
        var inward = true;
        foreach (var triangle in mesh.Triangles)
        {
            if (triangle.Face != cavity)
                continue;
            Add(triangle.A, triangle.B);
            Add(triangle.B, triangle.C);
            Add(triangle.C, triangle.A);
            var a = Held(triangle.A).OffsetFrom(center);
            var b = Held(triangle.B).OffsetFrom(center);
            var c = Held(triangle.C).OffsetFrom(center);
            var contribution = a.Dot(b.Cross(c)) / 6;
            inward &= contribution < 0;
            cavityVolume += contribution;
            triangles++;
        }
        await Assert.That(inward).IsTrue();
        await Assert.That(sides.Values.All(use => use == (2, 0))).IsTrue();
        await Assert.That(vertices.Count - sides.Count + triangles).IsEqualTo(2);
        await Assert.That(cavityVolume).IsEqualTo(-32 * Math.PI / 3).Within(.5);
        await Assert.That(mesh.GetSignedVolume() - cavityVolume).IsEqualTo(216000d).Within(1e-6);

        var seam = body.GetEdge(new(seamId));
        var samples = mesh.EdgeVertices[seamId];
        await Assert.That(samples.Length).IsEqualTo(segments + 1);
        await Assert.That(samples.Distinct().Count()).IsEqualTo(segments + 1);
        await Assert.That(mesh.TopologicalVertices[seam.StartVertex!.Value.Index]).IsEqualTo((int?)samples[0]);
        await Assert.That(mesh.TopologicalVertices[seam.EndVertex!.Value.Index]).IsEqualTo((int?)samples[^1]);
        var paired = true;
        var departure = 0d;
        for (var i = 0; i < samples.Length; i++)
        {
            var clock = seam.Interval.Evaluate(i / (double)segments);
            var expected = seam.Curve.Evaluate(clock, i == segments ? SplineKnotSide.Left : SplineKnotSide.Right);
            departure = Math.Max(departure, expected.OffsetFrom(Held(samples[i])).Length);
            if (i > 0)
                paired &= sides.GetValueOrDefault(Key(samples[i - 1], samples[i])) == (2, 0);
        }
        await Assert.That(departure).IsLessThanOrEqualTo(1e-6 + seam.Tolerance);
        await Assert.That(paired).IsTrue();

        Point3d Held(int index)
        {
            var p = mesh.Vertices[index];
            return new(p.X, p.Y, p.Z);
        }

        void Add(int a, int b)
        {
            vertices.Add(a);
            vertices.Add(b);
            var key = Key(a, b);
            var prior = sides.GetValueOrDefault(key);
            sides[key] = (prior.Count + 1, prior.Balance + (a < b ? 1 : -1));
        }

        static (int A, int B) Key(int a, int b) => a < b ? (a, b) : (b, a);
    }

    /// <summary>Keeps the small cavity closed when the native body-scale chord leaves two seam spans.</summary>
    [Test]
    public async Task Should_close_the_native_sphere_void_at_the_body_scale_chord()
    {
        const int cavity = 6;
        const int seam = 12;
        var record = await ReadSphereVoid();
        var chord = .01 * new Vector3d(60, 60, 60).Length;
        var mesh = BrepTessellator.Prepare(record, new BrepTessellationOptions(chord)).Evaluate();

        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();
        await Assert.That(mesh.UnmeshedFaces.IsEmpty && mesh.UnsampledEdges.IsEmpty).IsTrue();
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((0, 0, 4));

        var inward = mesh.Triangles.Where(triangle => triangle.Face == cavity).ToArray();
        var volume = 0d;
        var maximumSag = 0d;
        var inwardFacing = true;
        var center = new Point3d(0, 0, 30);
        foreach (var triangle in inward)
        {
            var a = At(triangle.A);
            var b = At(triangle.B);
            var c = At(triangle.C);
            var contribution = a.Dot(b.Cross(c)) / 6;
            inwardFacing &= contribution < 0;
            volume += contribution;
            maximumSag = Math.Max(maximumSag, Math.Abs(2 - a.Add(b).Add(c).Scale(1d / 3).Length));
        }
        await Assert.That(inwardFacing && inward.Length > 0).IsTrue();
        await Assert.That(maximumSag).IsLessThanOrEqualTo(chord);
        await Assert.That(mesh.GetSignedVolume() - volume).IsEqualTo(216000d).Within(1e-6);

        var stations = mesh.EdgeVertices[seam];
        await Assert.That(stations.Length).IsEqualTo(3);
        await Assert.That(Math.Abs(At(stations[1]).Z)).IsLessThanOrEqualTo(1e-12);
        for (var i = 1; i < stations.Length; i++)
        {
            var from = stations[i - 1];
            var to = stations[i];
            var balance = inward.Sum(triangle => Direction(triangle.A, triangle.B) +
                Direction(triangle.B, triangle.C) + Direction(triangle.C, triangle.A));
            await Assert.That(balance).IsEqualTo(0);
            await Assert.That(inward.Count(triangle => Direction(triangle.A, triangle.B) != 0 ||
                Direction(triangle.B, triangle.C) != 0 || Direction(triangle.C, triangle.A) != 0)).IsEqualTo(2);
            int Direction(int a, int b) => a == from && b == to ? 1 : a == to && b == from ? -1 : 0;
        }

        Vector3d At(int index)
        {
            var position = mesh.Vertices[index];
            return new Point3d(position.X, position.Y, position.Z).OffsetFrom(center);
        }
    }

    private static async Task<BrepRecord> ReadSphereVoid()
    {
        const string fixture = "block_with_sphere_void.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("4899AF4E10E3F31AFABE58D94571C4C1560B55BC13071CD178BD439E18220FE1");
        using var stream = new MemoryStream(bytes);
        using var gzip = new GZipStream(stream, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(json.RootElement);
    }
}
