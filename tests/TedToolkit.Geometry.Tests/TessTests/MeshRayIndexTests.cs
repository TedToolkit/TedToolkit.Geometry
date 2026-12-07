using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class MeshRayIndexTests
{
    [Test]
    public async Task Should_return_original_mesh_triangle_and_source_brep_face()
    {
        var body = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 4, 3, 2));
        var mesh = BrepTessellator.TessellateAll(body, new BrepTessellationOptions(.01));
        var index = mesh.CreateRayIndex(new(-1, -1, -1, 5, 4, 4), new(3, 4, 5));
        var hit = index.FindHit(new(1, 1, 3), new(0, 0, -2))!.Value;
        var triangle = mesh.Triangles[hit.Owner.Triangle];
        await Assert.That(triangle.Face).IsEqualTo(hit.Owner.Face);
        await Assert.That(mesh.Vertices[triangle.A].Z).IsEqualTo(2);
        await Assert.That(mesh.Vertices[triangle.B].Z).IsEqualTo(2);
        await Assert.That(mesh.Vertices[triangle.C].Z).IsEqualTo(2);
        await Assert.That(hit.Point).IsEqualTo(new(1, 1, 2));
        await Assert.That(hit.Distance).IsEqualTo(1);
        await Assert.That(hit.Normal).IsEqualTo(new(0, 0, 1));
    }

    [Test]
    public async Task Should_skip_zero_area_triangles_without_renumbering_mesh_triangles()
    {
        var mesh = new BrepMesh([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)], [new(0, 0, 1, 4), new(0, 1, 2, 9)], []);
        var index = mesh.CreateRayIndex(new(-1, -1, -1, 2, 2, 2), new(2, 2, 2));
        var hit = index.FindHit(new(.2, .2, 1), new(0, 0, -1))!.Value;
        await Assert.That(hit.Owner).IsEqualTo((1, 9));
        await Assert.That(hit.FaceIndex).IsEqualTo(0);
    }
}
