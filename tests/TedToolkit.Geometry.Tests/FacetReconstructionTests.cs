using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetReconstructionTests
{
    [Test]
    [Arguments("octahedron")]
    [Arguments("inward-octahedron")]
    [Arguments("translated-skew-octahedron")]
    [Arguments("octahedral-cavity")]
    [Arguments("cavity-and-detached-material")]
    [Arguments("cavity-without-owner")]
    [Arguments("tapered-ring")]
    [Arguments("collinear-subdivision")]
    [Arguments("box")]
    [Arguments("open-octahedron")]
    [Arguments("closed-zero-volume")]
    public async Task Should_reconstruct_the_pinned_faceted_solid_or_refuse_the_input(string key)
    {
        var reference = (await SolidCoreReference.ReadRecord("facet_reconstruction",
            "TEDTOOLKIT_FACET_RECONSTRUCTION_REFERENCE", key)).Record;
        var points = reference.GetProperty("points").EnumerateArray().Select(ReadPoint);
        var triangles = reference.GetProperty("triangles").EnumerateArray().Select(t => new FacetTriangleRecord(
            t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()));
        var mesh = new FacetMeshRecord([.. points], [.. triangles]);
        var expected = reference.GetProperty("result");
        var success = FacetExchangeOperations.TryReconstructFacetedMesh(mesh, reference.GetProperty("tolerance").GetDouble(),
            out var result, out var refusal);
        await Assert.That(success).IsEqualTo(!expected.TryGetProperty("error", out _)).Because($"{key}: {refusal}");
        if (result is null)
        {
            var reason = key == "open-octahedron" ? FacetReconstructionRefusalRecord.NonManifold : FacetReconstructionRefusalRecord.FacetedTopology;
            await Assert.That(refusal).IsEqualTo(reason);
            return;
        }

        var body = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result))!;
        body.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(body).IsManifoldSolid).IsTrue();
        await Assert.That(BrepOperations.TryGetFacetedVolume(body, out var volume)).IsTrue();
        await Assert.That(volume).IsEqualTo(expected.GetProperty("volume").GetDouble()).Within(1e-7);
        var nativeRegions = expected.GetProperty("regions").EnumerateArray().Select(r => (r[0].GetBoolean(), r[1].GetInt32())).Order();
        await Assert.That(body.Regions.Select(r => (r.IsVoid, r.Shells.Length)).Order().SequenceEqual(nativeRegions)).IsTrue();
        if (expected.GetProperty("kind").GetString() == "Faceted")
        {
            await Assert.That(body.Vertices.Length).IsEqualTo(expected.GetProperty("vertices").GetInt32());
            await Assert.That(body.Edges.Length).IsEqualTo(expected.GetProperty("edges").GetInt32());
            await Assert.That(body.Shells.Length).IsEqualTo(expected.GetProperty("shells").GetInt32());
            var nativeFaces = expected.GetProperty("faceRings").EnumerateArray().Select(f =>
                FaceKey(f.EnumerateArray().Select(r => r.EnumerateArray().Select(p => SourceIndex(ReadPoint(p))))));
            var managedFaces = body.Faces.Select(face => FaceKey(face.Loops.Select(index => LoopPoints(body, index).Select(SourceIndex))));
            await Assert.That(managedFaces.Order(StringComparer.Ordinal).SequenceEqual(nativeFaces.Order(StringComparer.Ordinal))).IsTrue().Because(key);
        }

        if (key is "tapered-ring" or "collinear-subdivision")
        {
            var tessellated = BrepTessellator.Tessellate(body);
            var tessellatedMesh = new FacetMeshRecord(tessellated.Vertices,
                [.. tessellated.Triangles.Select(t => new FacetTriangleRecord((uint)t.A, (uint)t.B, (uint)t.C))]);
            await Assert.That(FacetExchangeOperations.IsExactlyClosed(tessellatedMesh)).IsTrue();
            await Assert.That(FacetExchangeOperations.Measure(tessellatedMesh).SignedVolume).IsEqualTo(volume).Within(1e-7);
        }

        int SourceIndex(Coordinate3 point)
        {
            for (var i = 0; i < mesh.Positions.Length; i++)
            {
                var source = mesh.Positions[i];
                if (Math.Abs(point.X - source.X) <= 1e-9 && Math.Abs(point.Y - source.Y) <= 1e-9 && Math.Abs(point.Z - source.Z) <= 1e-9)
                    return i;
            }
            throw new InvalidOperationException($"No source position matches {point} within the record's roundoff allowance.");
        }
    }

    private static IEnumerable<Coordinate3> LoopPoints(BrepRecord body, int index)
    {
        foreach (var trim in body.Loops[index].Trims)
        {
            var edge = body.Edges[trim.Edge!.Value];
            yield return body.Vertices[(trim.IsReversed ? edge.EndVertex : edge.StartVertex)!.Value].Point;
        }
    }

    private static string FaceKey(IEnumerable<IEnumerable<int>> rings)
    {
        var keys = rings.Select(r =>
        {
            var corners = r.ToArray();
            var first = Array.IndexOf(corners, corners.Min());
            return string.Join(" ", corners.Skip(first).Concat(corners.Take(first)));
        }).ToArray();
        return string.Join(" | ", keys.Take(1).Concat(keys.Skip(1).Order(StringComparer.Ordinal)));
    }

    private static Coordinate3 ReadPoint(JsonElement point) => new(point[0].GetDouble(), point[1].GetDouble(), point[2].GetDouble());
}
