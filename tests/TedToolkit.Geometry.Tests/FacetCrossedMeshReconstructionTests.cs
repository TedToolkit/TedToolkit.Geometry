using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetCrossedMeshReconstructionTests
{
    [Test]
    [Arguments("separate-bore-axes")]
    [Arguments("xy-crossing-bores")]
    [Arguments("xy-crossing-binary32")]
    [Arguments("xz-crossing-bores")]
    public async Task Should_reconstruct_the_pinned_orthogonal_bores(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("facet_crossed_reconstruction",
            "TEDTOOLKIT_FACET_CROSSED_RECONSTRUCTION_REFERENCE", key)).Record;
        var source = ReadMesh(input);
        var success = FacetExchangeOperations.TryReconstructMesh(source, input.GetProperty("tolerance").GetDouble(),
            out var reconstruction, out var refusal);
        await Assert.That(success).IsTrue().Because($"{key} {refusal}");
        var copy = JsonSerializer.Deserialize<FacetMeshReconstructionRecord>(JsonSerializer.Serialize(reconstruction))!;
        var native = input.GetProperty("result");
        await Assert.That(copy.Kind.ToString()).IsEqualTo(native.GetProperty("kind").GetString()).Because(key);
        var body = BrepConverter.ToKernel(copy.Body, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(native.GetProperty("volume").GetDouble())
            .Within(key == "xy-crossing-binary32" ? .3 : 1e-4);
        var expected = native.GetProperty("cylinderRadii").EnumerateArray().Select(radius => radius.GetDouble()).ToArray();
        var actual = copy.Body.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().Select(label => label.Radius).ToArray();
        await Assert.That(expected.All(radius => actual.Any(probe => Math.Abs(probe - radius) <= 1e-5))).IsTrue();
        await Assert.That(actual.All(radius => expected.Any(probe => Math.Abs(probe - radius) <= 1e-5))).IsTrue();
        await Assert.That(copy.Body.Faces.Count(face => face.Plane is not null)).IsEqualTo(6);
    }

    [Test]
    [Arguments("box", FacetMeshReconstructionKind.Analytic)]
    [Arguments("tapered-ring", FacetMeshReconstructionKind.Faceted)]
    public async Task Should_dispatch_to_the_pinned_representation(string key, FacetMeshReconstructionKind expected)
    {
        var input = (await SolidCoreReference.ReadRecord("facet_reconstruction",
            "TEDTOOLKIT_FACET_RECONSTRUCTION_REFERENCE", key)).Record;
        var success = FacetExchangeOperations.TryReconstructMesh(ReadMesh(input), input.GetProperty("tolerance").GetDouble(),
            out var reconstruction, out var refusal);
        await Assert.That(success).IsTrue().Because(key);
        await Assert.That(refusal).IsEqualTo(FacetReconstructionRefusalRecord.None);
        await Assert.That(reconstruction!.Kind).IsEqualTo(expected);
        var body = BrepConverter.ToKernel(reconstruction.Body, validateTopology: true);
        await Assert.That(body.GetVolume()).IsEqualTo(input.GetProperty("result").GetProperty("volume").GetDouble()).Within(1e-7);
    }

    private static FacetMeshRecord ReadMesh(JsonElement input)
    {
        var points = input.GetProperty("points").EnumerateArray().Select(p =>
            new Coordinate3(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble()));
        var triangles = input.GetProperty("triangles").EnumerateArray().Select(t => new FacetTriangleRecord(
            t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()));
        return new([.. points], [.. triangles]);
    }
}
