using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class TryGetTriangleVerticesTests
{
    /// <summary>Compares oriented triangle lookup with valid, repeated, and invalid vertex indices.</summary>
    [Test]
    [Arguments("valid", 1)]
    [Arguments("repeated", 2)]
    [Arguments("invalid", 3)]
    [Arguments("invalid", -1)]
    public async Task Should_resolve_triangle_vertices_in_index_order(string scenario, int last)
    {
        var mesh = new BrepMesh([default, new(1, 2, 3), new(4, 5, 6)], [], []);
        var triangle = scenario == "invalid" ? new MeshTriangle(0, 1, last, 0) : new(2, 0, last, 0);
        var expected = (await CurvatureSampleReference.Read())[$"mesh-triangle-{scenario}"];
        var found = mesh.TryGetTriangleVertices(triangle, out var vertices);
        await Assert.That(found).IsEqualTo(expected[0] == 1);
        if (found)
        {
            var (a, b, c) = vertices;
            double[] actual = [a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z];
            await Assert.That(actual.SequenceEqual(expected[1..])).IsTrue();
        }
        else
            await Assert.That(vertices).IsEqualTo(default);
    }
}
