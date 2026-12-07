using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class BrepSpatialIndexTests
{
    [Test]
    [Arguments("box-all", -1d, -1d, -1d, 5d, 4d, 3d)]
    [Arguments("box-corner", -.1, -.1, -.1, .1, .1, .1)]
    [Arguments("box-face", 1d, 1d, -.1, 2d, 2d, .1)]
    [Arguments("box-empty", 1d, 1d, .8, 2d, 2d, 1.2)]
    [Arguments("cylinder-all", -3d, -3d, -1d, 3d, 3d, 5d)]
    [Arguments("cylinder-wall", -2.1, -.1, 1d, -1.9, .1, 3d)]
    public async Task Should_match_native_exact_brep_candidates(string name, double x, double y, double z, double a, double b, double c)
    {
        var source = name.StartsWith("box", StringComparison.Ordinal) ? BrepPrimitives.CreateBox(Frame3d.Identity, 4, 3, 2) :
            BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4);
        var index = source.CreateSpatialIndex();
        var window = new Bounds3d(x, y, z, a, b, c);
        var vertices = index.FindVertices(window);
        var edges = index.FindEdges(window);
        var faces = index.FindFaces(window);
        await HealingTopologyCases.CompareNumbers([vertices.Length, edges.Length, faces.Length], await Read(name), name);
        await Assert.That(vertices.SequenceEqual(Enumerable.Range(0, source.Vertices.Length).Select(i => new BrepVertexId(i))
            .Where(id => !new Bounds3d(source.GetVertex(id).Point).Expand(source.GetVertex(id).Tolerance).IsDisjointFrom(window)))).IsTrue();
        await Assert.That(edges.SequenceEqual(Enumerable.Range(0, source.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => !source.GetEdgeBounds(id).Expand(source.GetEdge(id).Tolerance).IsDisjointFrom(window)))).IsTrue();
        await Assert.That(faces.SequenceEqual(Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => !source.GetFaceBounds(id, modelTolerance: source.GetFace(id).Tolerance).IsDisjointFrom(window)))).IsTrue();
        await Assert.That(ReferenceEquals(index.Body, source)).IsTrue();
    }

    [Test]
    [Arguments("polygon-all", -1d, -1d, -1d, 3d, 2d, 1d)]
    [Arguments("polygon-edge-zone", .5, -.005, 0d, 1.5, -.004, 0d)]
    [Arguments("polygon-face-zone", .5, .4, .02, 1.5, .6, .025)]
    [Arguments("polygon-vertex-zone", -.016, -.016, -.016, -.012, -.012, -.012)]
    [Arguments("polygon-empty", .5, .4, .2, 1.5, .6, .3)]
    public async Task Should_match_native_polygon_entity_tolerances(string name, double x, double y, double z, double a, double b, double c)
    {
        var source = new PolygonBrep([new(0, 0, 0), new(2, 0, 0), new(2, 1, 0), new(0, 1, 0)], [new([[0, 1, 2, 3]], Tolerance: .03)])
            .WithVertexTolerances([.02, 0, 0, 0]).WithEdgeUseTolerances([.01, .01, .01, .01]);
        var index = source.CreateSpatialIndex();
        var box = new Bounds3d(x, y, z, a, b, c);
        await HealingTopologyCases.CompareNumbers([index.FindVertices(box).Length, index.FindEdges(box).Length, index.FindFaces(box).Length],
            await Read(name), name);
        await Assert.That(ReferenceEquals(index.Body, source)).IsTrue();
    }

    [Test]
    public async Task Should_keep_an_index_independent_of_a_modified_snapshot()
    {
        var original = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 3, 2);
        var before = original.CreateSpatialIndex();
        var after = original.Transform(Transform3d.Identity.Translate(new(20, 0, 0))).CreateSpatialIndex();
        var query = new Bounds3d(-1, -1, -1, 5, 4, 3);
        await Assert.That(before.FindVertices(query).Length).IsEqualTo(8);
        await Assert.That(after.FindVertices(query)).IsEmpty();
        await Assert.That(after.FindEdges(query)).IsEmpty();
        await Assert.That(after.FindFaces(query)).IsEmpty();
        var empty = new PolygonBrep([], []).CreateSpatialIndex();
        await Assert.That(empty.FindVertices(query)).IsEmpty();
        await Assert.That(before.FindVertices(Bounds3d.Empty)).IsEmpty();
        await Assert.That(() => original.CreateSpatialIndex(new(canceled: true))).Throws<OperationCanceledException>();
    }

    private static async Task<double[]> Read(string name) =>
        (await SolidCoreReference.ReadObservations("support_spatial_queries", "TEDTOOLKIT_SUPPORT_SPATIAL_QUERIES_REFERENCE"))[name];
}
