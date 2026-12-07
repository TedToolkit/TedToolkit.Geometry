using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetHintedExtrusionTests
{
    [Test]
    [Arguments("straight-different-phases", false)]
    [Arguments("stepped-different-phases", true)]
    [Arguments("tilted-float-input", true)]
    [Arguments("damage-outside-tolerance", true)]
    public async Task Should_recover_circular_walls_across_different_tessellation_phases(string key, bool stepped)
    {
        var reference = (await SolidCoreReference.ReadRecord("facet_hinted_extrusion",
            "TEDTOOLKIT_FACET_HINTED_EXTRUSION_REFERENCE", key)).Record;
        var points = reference.GetProperty("points").EnumerateArray().Select(p =>
            new Coordinate3(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble()));
        var triangles = reference.GetProperty("triangles").EnumerateArray().Select(t => new FacetTriangleRecord(
            t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()));
        var mesh = new FacetMeshRecord([.. points], [.. triangles]);
        var tolerance = reference.GetProperty("tolerance").GetDouble();
        var native = reference.GetProperty("result");
        var analytic = native.TryGetProperty("kind", out var kind) && kind.GetString() == "Analytic";
        var success = stepped
            ? FacetExchangeOperations.TryReconstructShoulderedExtrusion(mesh, tolerance, out var record)
            : FacetExchangeOperations.TryReconstructStraightExtrusion(mesh, tolerance, out record);
        await Assert.That(success).IsEqualTo(analytic).Because(key);
        if (record is null)
            return;
        var copy = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var body = BrepConverter.ToKernel(copy, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(native.GetProperty("volume").GetDouble()).Within(.03);
        var expected = native.GetProperty("cylinderRadii").EnumerateArray().Select(p => p.GetDouble()).ToArray();
        var actual = copy.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().Select(c => c.Radius).Order().ToArray();
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-4);
    }
}
