using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetShoulderedExtrusionTests
{
    [Test]
    [Arguments("square-shoulder")]
    [Arguments("relocated-square-shoulder")]
    [Arguments("two-eccentric-shoulders")]
    [Arguments("round-shoulder")]
    [Arguments("taper-without-shoulder")]
    [Arguments("open-shouldered-solid")]
    public async Task Should_match_pinned_shouldered_reconstruction(string key)
    {
        var (mesh, tolerance, expected) = await ReadCase(key);
        var success = FacetExchangeOperations.TryReconstructShoulderedExtrusion(mesh, tolerance, out var record);
        var analytic = expected.TryGetProperty("kind", out var kind) && kind.GetString() == "Analytic";
        await Assert.That(success).IsEqualTo(analytic).Because(key);
        if (record is null)
            return;
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(expected.GetProperty("volume").GetDouble()).Within(1e-6);
        var radii = record.Faces.Select(f => f.SurfaceLabel).OfType<CylinderSurfaceRecord>().Select(c => c.Radius).Order().ToArray();
        var expectedRadii = expected.GetProperty("cylinderRadii").EnumerateArray().Select(r => r.GetDouble()).ToArray();
        await Assert.That(radii.Length).IsEqualTo(expectedRadii.Length);
        for (var i = 0; i < radii.Length; i++)
            await Assert.That(radii[i]).IsEqualTo(expectedRadii[i]).Within(1e-8);
    }

    [Test]
    [Arguments("square-shoulder")]
    [Arguments("round-shoulder")]
    public async Task Should_cut_the_two_closed_parts_on_the_existing_shoulder(string key)
    {
        var (record, tolerance, _) = await ReadCase(key);
        var mesh = new FacetShellData(record.Positions.Select(p => new Point3d(p.X, p.Y, p.Z)).ToArray(),
            record.Triangles.Select(t => (t.A, t.B, t.C)).ToArray());
        await Assert.That(FacetReconstructionInput.Prepare(mesh, tolerance, out var prepared, out var axes))
            .IsEqualTo(FacetReconstructionRefusal.None);
        var size = FacetReconstructionInput.Size(prepared.Points);
        var epsilon = FacetReconstructionInput.WeldingTolerance(size, tolerance);
        var shoulder = FacetReconstruction.FindShoulders(prepared, axes, epsilon)[0];
        await Assert.That(shoulder.Axis).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(shoulder.Level).IsEqualTo(2).Within(1e-9);
        var below = FacetReconstruction.CutAtShoulder(prepared, shoulder, false, epsilon, CancellationToken.None);
        var above = FacetReconstruction.CutAtShoulder(prepared, shoulder, true, epsilon, CancellationToken.None);
        await Assert.That(below.HasValue).IsTrue();
        await Assert.That(above.HasValue).IsTrue();
        await Assert.That(FacetShells.IsExactlyClosed(below!.Value)).IsTrue();
        await Assert.That(FacetShells.IsExactlyClosed(above!.Value)).IsTrue();
        var splitVolume = Volume(below.Value) + Volume(above.Value);
        await Assert.That(splitVolume).IsEqualTo(Volume(prepared)).Within(1e-8);
    }

    [Test]
    public async Task Should_align_parallel_and_tangent_axes_with_independent_shoulders()
    {
        Vector3d[] shoulders = [new(0, 0, 1), new(5e-10, 0, 1)];
        var tangent = FacetReconstruction.AlignWithShoulders(new(1, 0, 2e-9), shoulders, 10, 1e-6);
        var parallel = FacetReconstruction.AlignWithShoulders(new(2e-9, 0, -1), shoulders, 10, 1e-6);
        await Assert.That(tangent).IsEqualTo((Vector3d?)new Vector3d(1, 0, 0));
        await Assert.That(parallel).IsEqualTo((Vector3d?)new Vector3d(0, 0, -1));
    }

    private static double Volume(FacetShellData mesh) => FacetSourceMesh.Measure(mesh.Points, mesh.Triangles, 1_000).SignedVolume;

    private static async Task<(FacetMeshRecord Mesh, double Tolerance, JsonElement Result)> ReadCase(string key)
    {
        var reference = (await SolidCoreReference.ReadRecord("facet_shouldered_extrusion",
            "TEDTOOLKIT_FACET_SHOULDERED_EXTRUSION_REFERENCE", key)).Record;
        var points = reference.GetProperty("points").EnumerateArray().Select(p =>
            new Coordinate3(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble()));
        var triangles = reference.GetProperty("triangles").EnumerateArray().Select(t => new FacetTriangleRecord(
            t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()));
        return (new([.. points], [.. triangles]), reference.GetProperty("tolerance").GetDouble(), reference.GetProperty("result"));
    }
}
