using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NativeTangentHoleMeshTests
{
    /// <summary>Keeps each hole wall and its edge ownership when two bores share a tangent line.</summary>
    [Test]
    public async Task Should_keep_balanced_tangent_hole_edges_in_the_native_plate()
    {
        // SolidCraft display_plan_tests.rs::holes_touching_at_a_point_are_watertight checks directed balance.
        const string fixture = "plate_with_holes_touching_at_points.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("5FDDF1C7103BABDC5C54E3AE4473EB30FA42B4DF10CE063B91FBC875E7D7C428");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var document = JsonDocument.Parse(compressed);
        var record = BrepConverter.FromSolidCoreRecord(document.RootElement);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((22, 60, 32));

        const double chord = .01;
        var options = new BrepTessellationOptions(chord, MeshTolerance.DisplayAngleRadians) { UseStructuredFaceGrids = true };
        var direct = BrepTessellator.TessellateAll(record, options);
        var prepared = BrepTessellator.Prepare(record, options, includeOpenGeometry: true).Evaluate();
        await Assert.That(direct.GetFacesWithTriangles(record.Faces.Length).All(face => face)).IsTrue();
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(prepared.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(prepared.EdgeVertices.Zip(direct.EdgeVertices).All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();

        var sides = new Dictionary<(int A, int B), List<(int Face, bool Forward)>>();
        foreach (var triangle in direct.Triangles)
        {
            Add(triangle.A, triangle.B, triangle.Face);
            Add(triangle.B, triangle.C, triangle.Face);
            Add(triangle.C, triangle.A, triangle.Face);
        }
        var tangencies = new HashSet<(int A, int B)>();
        foreach (var (first, second) in new[] { (45, 52), (47, 54), (49, 56), (51, 58) })
        {
            var edge = record.Edges[first];
            var coincident = record.Edges[second];
            await Assert.That((edge.StartVertex, edge.EndVertex)).IsEqualTo((coincident.StartVertex, coincident.EndVertex));
            var samples = direct.EdgeVertices[first];
            await Assert.That(samples.Length).IsEqualTo(2);
            await Assert.That(samples.SequenceEqual(direct.EdgeVertices[second])).IsTrue();
            var side = Key(samples[0], samples[1]);
            tangencies.Add(side);
            var uses = sides[side];
            var firstOwners = direct.EdgeFaces[first];
            var secondOwners = direct.EdgeFaces[second];
            await Assert.That(firstOwners.Length == 2 && secondOwners.Length == 2 && !firstOwners.Intersect(secondOwners).Any()).IsTrue();
            await Assert.That(uses.Count).IsEqualTo(4);
            await Assert.That(uses.Select(use => use.Face).Order().SequenceEqual(firstOwners.Concat(secondOwners).Order())).IsTrue();
            await Assert.That(firstOwners.All(owner => uses.Count(use => use.Face == owner) == 1)).IsTrue();
            await Assert.That(uses.Single(use => use.Face == firstOwners[0]).Forward ==
                uses.Single(use => use.Face == firstOwners[1]).Forward).IsFalse();
            await Assert.That(uses.Single(use => use.Face == secondOwners[0]).Forward ==
                uses.Single(use => use.Face == secondOwners[1]).Forward).IsFalse();
        }
        await Assert.That(tangencies.Count).IsEqualTo(4);
        await Assert.That(sides.All(pair => pair.Key.A != pair.Key.B &&
            (tangencies.Contains(pair.Key) ? pair.Value.Count == 4 : pair.Value is [var first, var second] && first.Forward != second.Forward))).IsTrue();

        var volume = direct.GetSignedVolume();
        var exact = 100 * 100 * 5 - 8 * Math.PI * 5 * 5 * 5;
        await Assert.That(volume).IsGreaterThan(0);
        await Assert.That(Math.Abs(volume - exact)).IsLessThanOrEqualTo(direct.GetSurfaceArea() * chord * 1.5 + 1e-9);

        void Add(int a, int b, int face)
        {
            var key = Key(a, b);
            if (!sides.TryGetValue(key, out var uses))
                sides.Add(key, uses = []);
            uses.Add((face, a < b));
        }

        static (int A, int B) Key(int a, int b) => (Math.Min(a, b), Math.Max(a, b));
    }
}
