using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeTorusDisplayChordTests
{
    /// <summary>Keeps both original seam sequences while the display facets meet the native chord criterion.</summary>
    [Test]
    [Arguments(.1, 33, 65)]
    [Arguments(.01, 65, 129)]
    public async Task Should_keep_the_native_torus_within_the_display_chord(double chord, int minor, int major)
    {
        var source = await ReadTorus();
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        var mesh = BrepTessellator.TessellateAll(source, new BrepTessellationOptions(chord, MeshTolerance.DisplayAngleRadians));
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measures.OpenEdges, measures.InvalidEdges, measures.Euler)).IsEqualTo((0, 0, 0));
        await Assert.That(measures.Volume).IsEqualTo(704 * Math.PI * Math.PI).Within(60);
        await Assert.That(mesh.GetFacesWithTriangles(1).Single()).IsTrue();
        await Assert.That(mesh.EdgeVertices.Select(edge => edge.Length).SequenceEqual(new[] { minor, major })).IsTrue();
        await Assert.That(mesh.EdgeVertices.All(edge => edge[0] == edge[^1])).IsTrue();
        var seedCount = (minor - 1) * (major - 1);
        if (chord == .1)
            await Assert.That(mesh.Vertices.Length).IsEqualTo(seedCount);
        else
            await Assert.That(mesh.Vertices.Length).IsGreaterThan(seedCount);

        var gap = 0d;
        for (var i = 0; i < mesh.EdgeVertices.Length; i++)
        {
            var edge = body.GetEdge(new(i));
            var indices = mesh.EdgeVertices[i];
            for (var j = 0; j < indices.Length; j++)
            {
                var parameter = edge.Interval.Evaluate(j / (double)(indices.Length - 1));
                var expected = edge.Curve.Evaluate(parameter, j == indices.Length - 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
                gap = Math.Max(gap, expected.OffsetFrom(Point(indices[j])).Length);
            }
        }
        await Assert.That(gap).IsLessThanOrEqualTo(1e-10);

        var maxCentroid = 0d;
        var maxMidpoint = 0d;
        var minAspect = double.PositiveInfinity;
        var minOutward = double.PositiveInfinity;
        var minNormalDot = 1d;
        foreach (var triangle in mesh.Triangles)
        {
            var a = Point(triangle.A);
            var b = Point(triangle.B);
            var c = Point(triangle.C);
            var ab = a.Midpoint(b);
            var centroid = ab.Along(c.OffsetFrom(ab), 1d / 3);
            maxCentroid = Math.Max(maxCentroid, Departure(centroid));
            maxMidpoint = Math.Max(maxMidpoint, Math.Max(Departure(ab), Math.Max(Departure(b.Midpoint(c)), Departure(c.Midpoint(a)))));
            var normal = b.OffsetFrom(a).Cross(c.OffsetFrom(a));
            var longest = Math.Max(a.OffsetFrom(b).LengthSquared,
                Math.Max(b.OffsetFrom(c).LengthSquared, c.OffsetFrom(a).LengthSquared));
            minAspect = Math.Min(minAspect, normal.Length / longest);
            var rho = double.Hypot(centroid.X, centroid.Y);
            minOutward = Math.Min(minOutward, normal.Dot(centroid.OffsetFrom(new(22 * centroid.X / rho, 22 * centroid.Y / rho, 0))));
            var (na, nb, nc) = (TorusNormal(a), TorusNormal(b), TorusNormal(c));
            minNormalDot = Math.Min(minNormalDot, Math.Min(na.Dot(nb), Math.Min(nb.Dot(nc), nc.Dot(na))));
        }
        // The pinned SolidCraft display test checks centroid departure and rejects needles.
        await Assert.That(maxCentroid).IsLessThanOrEqualTo(1.05 * chord);
        await Assert.That(maxMidpoint).IsLessThanOrEqualTo(chord);
        await Assert.That(minAspect).IsGreaterThan(1e-6);
        await Assert.That(minOutward).IsGreaterThan(0);
        await Assert.That(minNormalDot).IsGreaterThanOrEqualTo(Math.Cos(MeshTolerance.DisplayAngleRadians));
        await Assert.That(mesh.EdgeSamplingLimits.IsEmpty && mesh.FaceRefinementLimits.IsEmpty).IsTrue();

        Point3d Point(int index)
        {
            var point = mesh.Vertices[index];
            return new(point.X, point.Y, point.Z);
        }
    }

    /// <summary>Refuses a display torus when the initial grid exceeds the caller's interior budget.</summary>
    [Test]
    public async Task Should_respect_the_display_torus_face_budget()
    {
        var source = await ReadTorus();
        var options = new BrepTessellationOptions(.01, MeshTolerance.DisplayAngleRadians) { MaximumInteriorPointsPerFace = 0 };
        await Assert.That(() => BrepTessellator.TessellateAll(source, options)).Throws<NotSupportedException>()
            .WithMessageMatching("*the whole toroidal chart needs interior samples within the face budget*");
    }

    private static double Departure(Point3d point) => Math.Abs(double.Hypot(double.Hypot(point.X, point.Y) - 22, point.Z) - 4);

    private static Vector3d TorusNormal(Point3d point)
    {
        var radius = double.Hypot(point.X, point.Y);
        var normal = point.OffsetFrom(new(22 * point.X / radius, 22 * point.Y / radius, 0));
        return normal.Divide(normal.Length);
    }

    private static async Task<BrepRecord> ReadTorus()
    {
        const string fixture = "smlib_torus_22_4.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("7DC5D1152BCAE850BCB7B3A1C4434F5D4BD1A553E31E5EE7FA008993B8B801D4");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = JsonDocument.Parse(gzip);
        var source = BrepConverter.FromSolidCoreRecord(archive.RootElement);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }
}
