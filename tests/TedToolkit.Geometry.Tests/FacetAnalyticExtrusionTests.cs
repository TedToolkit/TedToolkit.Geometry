using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetAnalyticExtrusionTests
{
    [Test]
    [Arguments("fine-cylinder")]
    [Arguments("fine-cylinder-strict-sagitta")]
    [Arguments("coarse-octagon")]
    [Arguments("half-round")]
    [Arguments("hollow-cylinder")]
    [Arguments("relocated-hollow-cylinder")]
    [Arguments("incompatible-caps")]
    [Arguments("rectangular-prism")]
    [Arguments("detached-matching-prisms")]
    public async Task Should_match_the_pinned_straight_extrusion_and_preserve_supports(string key)
    {
        var reference = (await SolidCoreReference.ReadRecord("facet_analytic_extrusion",
            "TEDTOOLKIT_FACET_ANALYTIC_EXTRUSION_REFERENCE", key)).Record;
        var points = reference.GetProperty("points").EnumerateArray().Select(p =>
            new Coordinate3(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble()));
        var triangles = reference.GetProperty("triangles").EnumerateArray().Select(t => new FacetTriangleRecord(
            t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()));
        var mesh = new FacetMeshRecord([.. points], [.. triangles]);
        var expected = reference.GetProperty("result");
        var success = FacetExchangeOperations.TryReconstructStraightExtrusion(mesh, reference.GetProperty("tolerance").GetDouble(),
            out var body);
        await Assert.That(success).IsEqualTo(expected.GetProperty("kind").GetString() == "Analytic").Because(key);
        if (body is null)
            return;

        var restored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(body))!;
        var kernel = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(kernel.IsManifoldSolid).IsTrue();
        await Assert.That(kernel.GetVolume(1e-7)).IsEqualTo(expected.GetProperty("volume").GetDouble()).Within(1e-7);
        await Assert.That(kernel.GetMaterialCensus().SolidCount).IsEqualTo(expected.GetProperty("solidCount").GetInt32());
        var radii = restored.Faces.Select(f => f.SurfaceLabel).OfType<CylinderSurfaceRecord>().Select(c => c.Radius).Order().ToArray();
        var expectedRadii = expected.GetProperty("cylinderRadii").EnumerateArray().Select(r => r.GetDouble()).ToArray();
        await Assert.That(radii.Length).IsEqualTo(expectedRadii.Length).Because(key);
        for (var i = 0; i < radii.Length; i++)
            await Assert.That(radii[i]).IsEqualTo(expectedRadii[i]).Within(1e-8);
        await Assert.That(restored.Faces.Count(face => face.Plane is not null)).IsEqualTo(expected.GetProperty("planarFaces").GetInt32());
    }
}
