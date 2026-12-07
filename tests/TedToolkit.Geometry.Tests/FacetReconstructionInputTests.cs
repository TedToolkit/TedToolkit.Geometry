using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetReconstructionInputTests
{
    [Test]
    [Arguments("clean-box")]
    [Arguments("globally-inward-box")]
    [Arguments("mixed-winding-box")]
    [Arguments("open-box")]
    [Arguments("three-uses-of-edge")]
    [Arguments("missing-vertex")]
    [Arguments("exploded-box-weld")]
    [Arguments("collinear-sliver-preserves-junction")]
    [Arguments("collinear-only")]
    [Arguments("empty-surface")]
    [Arguments("invalid-tolerance")]
    [Arguments("too-many-facets")]
    [Arguments("too-many-positions")]
    [Arguments("outside-coordinate-budget")]
    public async Task Should_match_pinned_reconstruction_admission_and_enclosed_volume(string key)
    {
        var reference = (await SolidCoreReference.ReadRecord("facet_reconstruction_input",
            "TEDTOOLKIT_FACET_RECONSTRUCTION_INPUT_REFERENCE", key)).Record;
        var input = ReadMesh(reference);
        var nativeRefusal = reference.GetProperty("status").GetString();
        var success = FacetExchangeOperations.TryPrepareMeshReconstruction(input, Number(reference.GetProperty("tolerance")),
            out var prepared, out var refusal);
        await Assert.That(success).IsEqualTo(nativeRefusal == "None").Because(key);
        await Assert.That(refusal.ToString()).IsEqualTo(nativeRefusal);
        if (prepared is null)
            return;
        var restored = JsonSerializer.Deserialize<FacetReconstructionInputRecord>(JsonSerializer.Serialize(prepared))!;
        var mesh = restored.Mesh;
        await Assert.That(FacetExchangeOperations.IsExactlyClosed(mesh)).IsTrue();
        await Assert.That(FacetExchangeOperations.Measure(mesh).SignedVolume).IsEqualTo(reference.GetProperty("volume").GetDouble()).Within(1e-6);
        var used = mesh.Triangles.SelectMany(t => new[] { t.A, t.B, t.C }).Distinct().Count();
        await Assert.That(used).IsEqualTo(mesh.Positions.Length);
        if (key == "collinear-sliver-preserves-junction")
        {
            await Assert.That(mesh.Triangles.Length).IsEqualTo(6);
            await Assert.That(mesh.Positions.Length).IsEqualTo(5);
        }
        else
        {
            await Assert.That(mesh.Triangles.Length).IsEqualTo(12);
            await Assert.That(mesh.Positions.Length).IsEqualTo(8);
        }
        if (key == "clean-box")
        {
            var expect = new FacetReconstructionAxisRecord[] { new(new(1, 0, 0), 48), new(new(0, 1, 0), 32), new(new(0, 0, 1), 24) };
            await Assert.That(restored.Axes.SequenceEqual(expect)).IsTrue();
            var area = restored.Axes.Sum(axis => axis.DoubledArea) / 2;
            await Assert.That(area).IsEqualTo(FacetExchangeOperations.Measure(mesh).Area).Within(1e-9);
        }
    }

    private static FacetMeshRecord ReadMesh(JsonElement input)
    {
        var pointCount = input.GetProperty("pointCount").GetInt32();
        var triangleCount = input.GetProperty("triangleCount").GetInt32();
        if (pointCount > 150_000)
            return new([.. new Coordinate3[pointCount]], []);
        if (triangleCount > 50_000)
            return new([], [.. Enumerable.Repeat(new FacetTriangleRecord(0, 1, 2), triangleCount)]);
        return new([.. input.GetProperty("points").EnumerateArray().Select(p => new Coordinate3(Number(p[0]), Number(p[1]), Number(p[2])))],
            [.. input.GetProperty("triangles").EnumerateArray().Select(t => new FacetTriangleRecord(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()))]);
    }

    private static double Number(JsonElement value) => value.ValueKind == JsonValueKind.String ? double.NaN : value.GetDouble();
}
