using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetEdgeRepairTests
{
    [Test]
    [Arguments("already-closed")]
    [Arguments("single-missing-facet")]
    [Arguments("supporting-sheet-stays-open")]
    [Arguments("split-a-t-junction")]
    [Arguments("split-two-junctions")]
    [Arguments("translated-t-junction")]
    [Arguments("near-seam-weld")]
    public async Task Should_match_single_part_rust_repairs_at_open_edges(string key)
    {
        var native = (await SolidCoreReference.ReadRecord("facet_edge_repair", "TEDTOOLKIT_FACET_EDGE_REPAIR_REFERENCE", key)).Record;
        var mesh = new FacetMeshRecord([.. native.GetProperty("points").EnumerateArray()
                .Select(p => new Coordinate3(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble()))],
            [.. native.GetProperty("triangles").EnumerateArray()
                .Select(t => new FacetTriangleRecord(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()))]);
        await Assert.That(FacetExchangeOperations.TryRepairOpenEdges(mesh, out var result)).IsTrue();
        await Assert.That(result!.Positions.SequenceEqual(mesh.Positions)).IsTrue();
        await Assert.That(result.Triangles.Length).IsEqualTo(native.GetProperty("faces").GetInt32());
        await Assert.That(FacetExchangeOperations.IsExactlyClosed(result)).IsEqualTo(native.GetProperty("closed").GetBoolean());
        var measures = FacetExchangeOperations.Measure(result);
        await Assert.That(measures.Area).IsEqualTo(native.GetProperty("area").GetDouble()).Within(1e-8);
        await Assert.That(measures.SignedVolume).IsEqualTo(native.GetProperty("volume").GetDouble()).Within(1e-8);
    }

    [Test]
    public async Task Should_refuse_missing_indices_without_a_partial_repair()
    {
        var source = new FacetMeshRecord([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)], [new(0, 1, 2), new(1, 2, 3)]);
        await Assert.That(FacetExchangeOperations.TryRepairOpenEdges(source, out var output)).IsFalse();
        await Assert.That(output).IsNull();
    }
}
