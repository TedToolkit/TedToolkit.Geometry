using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class GetFaceEdgesTests
{
    /// <summary>Compares ordered face-to-edge incidence including a wire and a three-face edge.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_find_each_incident_edge_once(int face)
    {
        var mesh = new BrepMesh([], [], [[], [], [], [], []]) { EdgeFaces = [[1, 0], [0], [], [1, 2], [0, 1, 2]] };
        var expected = (await CurvatureSampleReference.Read())[$"mesh-face-edges-{face}"];
        await Assert.That(mesh.GetFaceEdges(face).SequenceEqual(expected.Select(index => (int)index))).IsTrue();
    }

    /// <summary>Checks that tessellation copies the radial incidence and deduplicates the two uses of a seam.</summary>
    [Test]
    public async Task Should_preserve_radial_faces_when_building_a_periodic_mesh()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3);
        var record = BrepConverter.ToRecordWithRadialUses(cylinder);
        var mesh = BrepTessellator.Tessellate(record, 36);
        var references = await CurvatureSampleReference.Read();
        await Assert.That(mesh.EdgeFaces.Length).IsEqualTo(mesh.EdgeVertices.Length);
        var faceCounts = Enumerable.Range(0, record.Faces.Length).Select(face => (double)mesh.GetFaceEdges(face).Length).Order();
        var edgeCounts = mesh.EdgeFaces.Select(faces => (double)faces.Length).Order();
        await Assert.That(faceCounts.SequenceEqual(references["mesh-cylinder-face-counts"])).IsTrue();
        await Assert.That(edgeCounts.SequenceEqual(references["mesh-cylinder-edge-counts"])).IsTrue();

        var sawSeam = false;
        for (var i = 0; i < mesh.EdgeFaces.Length; i++)
        {
            var uses = cylinder.GetRadialEdgeUses(new(i)).ToArray();
            var faces = uses.Select(use => use.Face.Index).Distinct().ToArray();
            await Assert.That(mesh.EdgeFaces[i].SequenceEqual(faces)).IsTrue();
            sawSeam |= uses.Length > 1 && faces.Length == 1;
        }
        await Assert.That(sawSeam).IsTrue();
    }
}
