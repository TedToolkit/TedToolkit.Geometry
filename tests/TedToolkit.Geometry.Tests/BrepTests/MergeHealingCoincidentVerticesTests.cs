using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class MergeHealingCoincidentVerticesTests
{
    /// <summary>Checks native survivor identities, moved points, edge intervals, and immutable Record publication.</summary>
    [Test]
    [Arguments("cluster")]
    [Arguments("strict")]
    [Arguments("cell-boundary")]
    [Arguments("diagonal-boundary")]
    [Arguments("wire-join")]
    [Arguments("wire-retrim")]
    [Arguments("point-wire")]
    [Arguments("disjoint-pairs")]
    public async Task Should_match_native_vertex_merge_result(string name)
    {
        var expected = await SolidCoreReference.ReadObservations("healing_topology", "TEDTOOLKIT_HEALING_TOPOLOGY_REFERENCE");
        var source = HealingTopologyCases.Create(name);
        var result = source.MergeHealingCoincidentVertices();
        var removed = result.Merges.Select(merge => merge.Removed.Index).ToHashSet();
        var vertexSources = Enumerable.Range(0, source.Vertices.Length).Where(i => !removed.Contains(i)).ToArray();
        var edgeSources = Enumerable.Range(0, source.Edges.Length).ToArray();
        await Assert.That(result.Refusals.Length).IsEqualTo(0);
        await HealingTopologyCases.CompareTopology(result.Body, vertexSources, edgeSources, expected, name);
        var input = BrepConverter.ToRecord(source);
        var published = BrepOperations.MergeHealingCoincidentVertices(input);
        await Assert.That(published.Merges.SequenceEqual(result.Merges)).IsTrue();
        await HealingTopologyCases.CompareTopology(BrepConverter.ToKernel(published.Body, validateTopology: true),
            vertexSources, edgeSources, expected, name);
        await Assert.That(input.Vertices.Length).IsEqualTo(source.Vertices.Length);
        if (result.Merges.IsEmpty)
            await Assert.That(ReferenceEquals(input, published.Body)).IsTrue();
        if (name is "wire-join" or "wire-retrim")
            await Assert.That(result.Body.Shells.Length).IsEqualTo(1);
        if (name == "wire-retrim")
            await Assert.That(result.Body.Edges.ToArray().Max(edge => edge.Interval.Min)).IsGreaterThan(0);
    }

    /// <summary>Checks that a short lamina edge is squeezed and a long edge becomes a retained closed boundary.</summary>
    [Test]
    [Arguments("lamina-short")]
    [Arguments("lamina-long")]
    public async Task Should_match_native_common_edge_decisions(string name)
    {
        var expected = await SolidCoreReference.ReadObservations("healing_topology", "TEDTOOLKIT_HEALING_TOPOLOGY_REFERENCE");
        Point3d[] points = [default, new(.00055, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        var curves = points.Select((point, index) => (ICurve3d)new LineSegment3d(point, points[(index + 1) % points.Length])).ToArray();
        if (name == "lamina-long")
            curves[0] = BSplineCurve.FromControlNet(2, [points[0], new(.000275, -.5, 0), points[1]], [0, 0, 0, 1, 1, 1]);
        var order = Enumerable.Range(0, points.Length).OrderBy(i => points[i].X).ThenBy(i => points[i].Y).ToArray();
        var sourceVertices = order.Select(i => new BrepVertex(points[i]) { Tolerance = i is 0 or 1 ? .0003 : 1e-5 }).ToArray();
        var sourceEdges = curves.Select((curve, i) => new BrepEdge(curve, new(0, 1),
            new(Array.IndexOf(order, i)), new(Array.IndexOf(order, (i + 1) % points.Length))) { Tolerance = 1e-5 }).ToArray();
        var loop = new BrepLoop(curves.Select((curve, i) => new BrepEdgeUse(new(i), false, curve)).ToArray());
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var face = new BrepFace(plane, new(-.01, -.51, 1.01, 1.01), [new(0)]);
        var shell = new BrepShell(new(0), [new(new(0), false), new(new(0), true)]);
        var source = new Brep(sourceVertices, sourceEdges, [loop], [face], [shell], [new(true, [new(0)])]);
        var result = source.MergeHealingCoincidentVertices();
        await Assert.That(result.Refusals.Length).IsEqualTo(0);
        await Assert.That(result.Merges.Length).IsEqualTo(1);
        var joint = result.Merges[0];
        await Assert.That(joint.DeletedEdge.HasValue).IsEqualTo(name == "lamina-short");
        double[] stats = [result.Body.Edges.Length, result.Body.Vertices.Length,
            result.Body.Edges.ToArray().Count(edge => edge.StartVertex == edge.EndVertex), joint.Point.X, joint.Tolerance];
        await HealingTopologyCases.CompareNumbers(stats, expected[$"{name}-result"], "common edge decision");
        await Assert.That(result.Body.CheckTopology().Length).IsEqualTo(0);
    }
}
