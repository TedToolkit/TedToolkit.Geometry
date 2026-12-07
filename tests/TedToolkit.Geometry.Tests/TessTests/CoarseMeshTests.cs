using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class CoarseMeshTests
{
    [Test]
    public async Task Should_match_the_native_coarse_mesh_chord_and_angle_presets()
    {
        var native = (await ReadRust())["coarse-tolerance"];
        (double Size, int Detail)[] cases = [(100, 0), (100, 1), (100, 2), (100, 8), (100, 9), (.001, 8)];
        for (var i = 0; i < cases.Length; i++)
        {
            var (size, detail) = cases[i];
            var rule = MeshTolerance.ForCoarseSize(size, detail);
            await Assert.That(rule.Chord).IsEqualTo(native[2 * i]).Within(1e-14);
            await Assert.That(rule.FacetAngleRadians).IsEqualTo(native[2 * i + 1]);
        }
    }

    [Test]
    [Arguments("coarse-preflight", 5)]
    [Arguments("coarse-over", 11)]
    [Arguments("coarse-exact", 12)]
    [Arguments("coarse-sequence", 32)]
    public async Task Should_charge_only_accepted_complete_meshes(string name, int budget)
    {
        var native = (await ReadRust())[name];
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 3, 4, 12));
        for (var i = 0; i < native.Length; i += 3)
        {
            var success = BrepTessellator.TryCreateCoarseMesh(record, ref budget, out var mesh);
            await Assert.That(success).IsEqualTo(native[i] == 1);
            await Assert.That(budget).IsEqualTo((int)native[i + 1]);
            await Assert.That(mesh?.Triangles.Length ?? 0).IsEqualTo((int)native[i + 2]);
            if (mesh is not null)
            {
                await Assert.That(mesh.Triangles.Select(triangle => triangle.Face).Distinct().Count()).IsEqualTo(6);
                await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(12);
                await Assert.That(mesh.Vertices.Length).IsEqualTo(8);
            }
        }
    }

    [Test]
    public async Task Should_leave_budget_unchanged_after_a_nonfinite_mesh()
    {
        var native = (await ReadRust())["coarse-nonfinite"];
        var invalid = new BrepMesh([new(0, double.NaN, 0)], [], []);
        var remaining = 10;
        var success = BrepTessellator.TryChargeCoarseMesh(invalid, ref remaining);
        await Assert.That(success).IsEqualTo(native[0] == 1);
        await Assert.That(remaining).IsEqualTo((int)native[1]);
    }

    [Test]
    public async Task Should_keep_lower_dimensional_geometry_at_zero_triangle_budget()
    {
        var point = new Brep([new(new Point3d(1, 2, 3))], [], [], [],
            [new(new(0), [], [], new(0))], [new(true, [new(0)])]);
        var record = BrepConverter.ToRecordWithRadialUses(point);
        var budget = 0;
        await Assert.That(BrepTessellator.TryCreateCoarseMesh(record, ref budget, out var mesh)).IsTrue();
        await Assert.That(budget).IsEqualTo(0);
        await Assert.That(mesh!.Triangles.Length).IsEqualTo(0);
        await Assert.That(mesh.Vertices.Single()).IsEqualTo(record.Vertices.Single().Point);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("coarse_mesh", "TEDTOOLKIT_COARSE_MESH_SOLIDCORE_REFERENCE");
}
