using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SurfaceTessellationCacheTests
{
    /// <summary>Compares the complete leaf coverage, classifications, and edge occurrences with the native tessellation cache.</summary>
    [Test]
    [Arguments("hole", 1d, .12, 1e-6, 0d)]
    [Arguments("anisotropic", 2d, .18, .001, 0d)]
    [Arguments("anisotropic", 2d, .18, .001, 1d / 16)]
    public async Task Should_implant_polygon_edges_and_classify_the_clear_cells(
        string key, double scale, double side, double tolerance, double twist)
    {
        var reference = await SolidCoreReference.ReadObservations("prepared_geometry", "TEDTOOLKIT_PREPARED_GEOMETRY_REFERENCE");
        var expected = reference["cache-" + key];
        var polygon = key == "hole"
            ? new PolygonBrep([new(.14, .14, 0), new(.86, .14, 0), new(.86, .86, 0), new(.14, .86, 0),
                new(.37, .37, 0), new(.37, .63, 0), new(.63, .63, 0), new(.63, .37, 0)],
                [new([[0, 1, 2, 3], [4, 5, 6, 7]], SourceFace: 17, Tolerance: 1e-6)])
            : new PolygonBrep([new(.12, .29, 0), new(.6672, .1, 0), new(.89, .72, 0), new(.31, .91, 0)],
                [new([[0, 1, 2, 3]], SourceFace: 17, Tolerance: 1e-6)]);
        polygon = polygon.WithEdgeUseTolerances([.. Enumerable.Repeat(tolerance, polygon.EdgeUses.Length)]);
        var surface = Patch(scale, twist);
        var options = new SurfaceSubdivisionOptions(MaximumSideLength: side);
        var cache = SurfaceTessellationCache.Create(surface, polygon, options: options);
        if (twist != 0)
        {
            // The native capture is affine. The twisted patch has straight isocurves with the same split counts.
            // The diamond's recorded classes and edge masks also survive the small change in its tangent scales.
            var countU = (int)(Math.Sqrt(scale * scale + twist * twist) / side + 1);
            var countV = (int)(Math.Sqrt(1 + twist * twist) / side + 1);
            await Assert.That((countU, countV)).IsEqualTo((12, 6));
            await Assert.That(surface.CreateSubdivisionTree(options).EnumerateLeaves().Count()).IsEqualTo(128);
        }
        var leaves = cache.Tree.EnumerateLeaves()
            .OrderBy(node => node.Data!.ParameterBounds.Min.X).ThenBy(node => node.Data!.ParameterBounds.Min.Y).ToArray();

        await Assert.That(leaves.Length).IsEqualTo(expected.Length / 6);
        for (var i = 0; i < leaves.Length; i++)
        {
            var node = leaves[i];
            var data = node.Data!;
            var uv = data.ParameterBounds;
            var start = 6 * i;
            await Assert.That(uv.Min.X).IsEqualTo(expected[start]).Within(4e-15);
            await Assert.That(uv.Min.Y).IsEqualTo(expected[start + 1]).Within(4e-15);
            await Assert.That(uv.Max.X).IsEqualTo(expected[start + 2]).Within(4e-15);
            await Assert.That(uv.Max.Y).IsEqualTo(expected[start + 3]).Within(4e-15);
            await Assert.That((int)data.Classification).IsEqualTo((int)expected[start + 4]).Because($"leaf {i}: {uv}");
            var edgeBits = cache.GetBoundaryEdgeUses(node).Sum(edge => 1 << edge);
            await Assert.That(edgeBits).IsEqualTo((int)expected[start + 5]).Because($"leaf {i}: {uv}");
            if (data.Classification == SurfaceNodeClassification.Inside)
                await Assert.That((int)data.Face!).IsEqualTo(17);
        }
        await Assert.That(leaves.Any(leaf => leaf.Data!.Classification == SurfaceNodeClassification.Inside)).IsTrue();
        await Assert.That(leaves.Any(leaf => leaf.Data!.Classification == SurfaceNodeClassification.Outside)).IsTrue();
        await Assert.That(cache.Tree.Nodes.All(node => node.Data!.IsMarked)).IsTrue();
        await Assert.That(cache.Tree.Root!.Data!.Classification).IsEqualTo(SurfaceNodeClassification.Boundary);
        await Assert.That(ReferenceEquals(cache.Tree.Owner, surface)).IsTrue();
    }

    /// <summary>Clamps a polygon around a clipped domain and retains interior leaves and shared-cell boundaries.</summary>
    [Test]
    public async Task Should_classify_the_crop_of_a_polygon_in_the_active_chart()
    {
        var polygon = new PolygonBrep([new(0, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [new([[0, 1, 2, 3]])]);
        var plane = Patch(1);
        var domain = new Bounds2d(.1, .2, .8, .9);
        var cache = SurfaceTessellationCache.Create(plane, polygon, domain: domain, options: new(MaximumSideLength: .11));

        await Assert.That(cache.Tree.Root!.Data!.ParameterBounds).IsEqualTo(domain);
        var leaves = cache.Tree.EnumerateLeaves().ToArray();
        await Assert.That(leaves.Count(node => node.Data!.Classification == SurfaceNodeClassification.Inside)).IsGreaterThan(0);
        await Assert.That(leaves.Any(node => node.Data!.Classification == SurfaceNodeClassification.Outside)).IsFalse();
        await Assert.That(leaves.Where(node => node.Data!.Classification == SurfaceNodeClassification.Boundary)
            .All(node => !cache.GetBoundaryEdgeUses(node).IsEmpty)).IsTrue();
        await Assert.That(() => SurfaceTessellationCache.Create(plane, polygon, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_keep_recursive_subdivision_when_opposite_rulings_turn_past_the_block_limit()
    {
        var surface = Patch(2, 1);
        var polygon = new PolygonBrep([new(.1, .1, 0), new(.9, .1, 0), new(.9, .9, 0), new(.1, .9, 0)], [new([[0, 1, 2, 3]])]);
        var options = new SurfaceSubdivisionOptions(MaximumSideLength: .18);
        var expected = surface.CreateSubdivisionTree(options).EnumerateLeaves().Select(node => node.Data!.ParameterBounds).ToArray();
        var cache = SurfaceTessellationCache.Create(surface, polygon, options: options);
        var actual = cache.Tree.EnumerateLeaves().Select(node => node.Data!.ParameterBounds).ToArray();

        await Assert.That(expected.Length).IsGreaterThan(1);
        await Assert.That(actual.SequenceEqual(expected)).IsTrue();
        await Assert.That(cache.Tree.Nodes.All(node => node.Data!.IsMarked)).IsTrue();
        await Assert.That(ReferenceEquals(cache.Tree.Owner, surface)).IsTrue();
    }

    [Test]
    public async Task Should_keep_recursive_subdivision_when_a_curved_block_needs_subminimum_parameter_widths()
    {
        const double uLength = 180.25;
        const double vLength = .025;
        const double twist = 1d / 256;
        const double side = .18;
        var surface = Patch(uLength, twist, vLength);
        var polygon = new PolygonBrep([new(.1, .1, 0), new(.9, .1, 0), new(.9, .9, 0), new(.1, .9, 0)], [new([[0, 1, 2, 3]])]);
        var options = new SurfaceSubdivisionOptions(MaximumSideLength: side);
        var countU = (int)(Math.Sqrt(uLength * uLength + twist * twist) / side + 1);
        var countV = (int)(Math.Sqrt(vLength * vLength + twist * twist) / side + 1);
        await Assert.That((countU, countV)).IsEqualTo((1002, 1));

        var expected = surface.CreateSubdivisionTree(options).EnumerateLeaves().Select(node => node.Data!.ParameterBounds).ToArray();
        var cache = SurfaceTessellationCache.Create(surface, polygon, options: options);
        var actual = cache.Tree.EnumerateLeaves().Select(node => node.Data!.ParameterBounds).ToArray();
        await Assert.That(expected.Length).IsEqualTo(1024);
        await Assert.That(actual.SequenceEqual(expected)).IsTrue();
    }

    private static BSplineSurface Patch(double scale, double twist = 0, double height = 1) =>
        new(1, 1, [default, new(0, height, 0), new(scale, 0, 0), new(scale, height, twist)], [0, 0, 1, 1], [0, 0, 1, 1]);
}
