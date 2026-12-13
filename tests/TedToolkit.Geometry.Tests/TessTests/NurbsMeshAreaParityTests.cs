using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NurbsMeshAreaParityTests
{
    [Test]
    public async Task Should_discard_triangles_whose_squared_area_underflows()
    {
        const double side = 1e-100;
        Point3d[] controls = [new(0, 0, 0), new(0, side, 0), new(side, 0, 0), new(side, side, 0)];
        var surface = new BSplineSurface(1, 1, controls, [0, 0, 1, 1], [0, 0, 1, 1]);
        NurbsTrimVertex[] boundary =
        [
            new(new(0, 0), controls[0]), new(new(1, 0), controls[2]),
            new(new(1, 1), controls[3]), new(new(0, 1), controls[1]),
        ];

        var mesh = NurbsSurfaceTessellator.Tessellate(surface, [boundary], 1e-101, minimumCells: 4,
            maximumDivisionsPerSpan: 4);

        // The pinned mesh_trimmed squares the cross product in model-space coordinates.
        await Assert.That(mesh.GridSize).IsEqualTo((5, 5));
        await Assert.That(mesh.Triangles.Length).IsEqualTo(0);
        await Assert.That(mesh.DroppedDegenerateTriangles).IsEqualTo(32);
    }
}
