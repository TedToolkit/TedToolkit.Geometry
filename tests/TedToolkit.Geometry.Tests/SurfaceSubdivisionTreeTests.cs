namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceSubdivisionTreeTests
{
    private const int ValuesPerNode = 12;
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments("single")]
    [Arguments("odd-grid")]
    [Arguments("size")]
    [Arguments("size-min-stop")]
    [Arguments("aspect")]
    [Arguments("chord")]
    [Arguments("turn")]
    public async Task Should_match_the_native_subdivision_tree(string name)
    {
        var native = await Native();
        var row = native[name];
        var root = MakeSurface(name, out var options);
        var tree = root.CreateSubdivisionTree(options);
        await Assert.That(ReferenceEquals(tree.Owner, root)).IsTrue();
        await Assert.That(tree.Nodes.Count).IsEqualTo((int)row[0]);
        var pending = new Stack<SpatialTreeNode<SurfaceSubdivisionData>>();
        pending.Push(tree.Root!);
        var at = 1;
        while (pending.TryPop(out var node))
        {
            var data = node.Data!;
            await Assert.That(data is BezierSurfaceSubdivisionData).IsEqualTo(row[at] == 1);
            await Assert.That(data.SplitAxis).IsEqualTo((SurfaceSplitAxis)row[at + 1]);
            var expectedUv = new Bounds2d(row[at + 2], row[at + 3], row[at + 4], row[at + 5]);
            await Assert.That(data.ParameterBounds).IsEqualTo(expectedUv);
            var expectedMin = new Point3d(row[at + 6], row[at + 7], row[at + 8]);
            var expectedMax = new Point3d(row[at + 9], row[at + 10], row[at + 11]);
            await Assert.That(node.Bounds.Min.OffsetFrom(expectedMin).Length).IsLessThan(1e-11);
            await Assert.That(node.Bounds.Max.OffsetFrom(expectedMax).Length).IsLessThan(1e-11);
            at += ValuesPerNode;
            if (node.FirstChild is { } first)
            {
                await Assert.That(ReferenceEquals(first.Parent, node)).IsTrue();
                pending.Push(node.SecondChild!);
                pending.Push(first);
            }
        }
        await Assert.That(at).IsEqualTo(row.Length);
    }

    [Test]
    public async Task Should_cover_a_clipped_rational_chart_in_the_original_parameterization()
    {
        var surface = Plane(3, [0, .2, .7, 1], [0, .4, 1], rational: true);
        var domain = new Bounds2d(.1, .2, .8, .9);
        var tree = surface.CreateSubdivisionTree(domain: domain);
        await Assert.That(tree.Root!.Data!.ParameterBounds).IsEqualTo(domain);
        var leaves = tree.EnumerateLeaves().ToArray();
        await Assert.That(leaves.Length).IsEqualTo(6);
        foreach (var leaf in leaves)
        {
            var patch = (BezierSurfaceSubdivisionData)leaf.Data!;
            await Assert.That(domain.Contains(patch.ParameterBounds.Min) && domain.Contains(patch.ParameterBounds.Max)).IsTrue();
            foreach (var fraction in new[] { 0d, .24, .76, 1 })
            {
                var uv = patch.ParameterBounds.Evaluate(fraction, 1 - fraction);
                await Assert.That(leaf.Bounds.Contains(surface.Evaluate(uv.X, uv.Y))).IsTrue();
            }
        }
    }

    [Test]
    public async Task Should_classify_the_trimmed_hierarchy_and_feed_it_to_the_voxel_consumer()
    {
        var original = TrimmedFaceSilhouetteTests.HoledBowl();
        var support = original.Faces[0].Surface.InsertKnotsU([.1, .2, .45, .55, .8])
            .InsertKnotsV([.1, .2, .45, .55, .8]);
        var face = new BrepFace(support, original.Faces[0].Loops.ToArray());
        var body = new Brep(original.Vertices.ToArray(), original.Edges.ToArray(), original.Loops.ToArray(), [face],
            original.Shells.ToArray(), original.Regions.ToArray());
        var tree = body.CreateFaceSubdivisionTree(Face);
        var leaves = tree.EnumerateLeaves().ToArray();
        var inside = At(new(.15, .15));
        var boundary = At(new(.085, .15));
        var outside = At(new(.5, .5));
        await Assert.That(inside.Classification).IsEqualTo(SurfaceNodeClassification.Inside);
        await Assert.That(ReferenceEquals(inside.Face, face)).IsTrue();
        await Assert.That(boundary.Classification).IsEqualTo(SurfaceNodeClassification.Boundary);
        await Assert.That(outside.Classification).IsEqualTo(SurfaceNodeClassification.Outside);
        await Assert.That(outside.Face).IsNull();

        var prepared = SurfaceGridPatch<BrepFaceId>.ExpandHierarchy(Face, support, tree, .002);
        var grid = new VoxelGrid3d<SurfaceGridPatch<BrepFaceId>>(new(-.1, -.1, -1, 1.1, 1.1, 3.1), 4, 4, 4, prepared);
        var down = new Vector3d(0, 0, -1);
        await Assert.That(grid.FindNearestSurfaceHit(new(.5, .5, 3), down)).IsNull();
        var witness = grid.FindNearestSurfaceHit(new(.15, .15, 3), down, tolerance: 1e-8)!.Value;
        await Assert.That(witness.Owner).IsEqualTo(Face);
        await Assert.That(witness.Point.Z).IsEqualTo(.045).Within(1e-8);
        await Assert.That(grid.FindNearestSurfaceHit(new(.43, .5, 3), down, tolerance: 1e-8,
            accept: (_, uv) => body.ClassifyFaceUv(Face, uv).Location != BrepFacePointLocation.Outside)).IsNull();

        SurfaceSubdivisionData At(Point2d uv) => leaves.Single(node => node.Data!.ParameterBounds.Contains(uv)).Data!;
    }

    [Test]
    public async Task Should_validate_the_chart_and_options_and_honor_cancellation()
    {
        var plane = Plane(1, [0, 1], [0, 1]);
        await Assert.That(() => plane.CreateSubdivisionTree(new(MaximumSideLength: double.NaN))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => plane.CreateSubdivisionTree(domain: new Bounds2d(.5, .5, .5, 1)))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => plane.CreateSubdivisionTree(cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static BSplineSurface MakeSurface(string name, out SurfaceSubdivisionOptions options)
    {
        options = name switch
        {
            "size" => new(MaximumSideLength: .75),
            "size-min-stop" => new(MaximumSideLength: .1, MinimumSideLength: 1.1),
            "aspect" => new(MaximumAspectRatio: 2),
            "chord" => new(ChordHeightTolerance: .18),
            "turn" => new(TurningAngleTolerance: .55),
            _ => default,
        };
        return name switch
        {
            "odd-grid" => Plane(3, [0, .2, .7, 1], [0, .4, 1]),
            "aspect" => Plane(4, [0, 1], [0, 1]),
            "chord" or "turn" => new(2, 1, [default, new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1), new(1, 1, 1)],
                [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]),
            _ => Plane(1, [0, 1], [0, 1]),
        };
    }

    private static BSplineSurface Plane(double scale, double[] u, double[] v, bool rational = false)
    {
        var controls = u.SelectMany(x => v.Select(y => new Point3d(scale * x, y, 0))).ToArray();
        var weights = rational ? Enumerable.Range(1, controls.Length).Select(i => 1 + i / 6d).ToArray() : [];
        return new(1, 1, controls, [u[0], .. u, u[^1]], [v[0], .. v, v[^1]], weights);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("surface_subdivision_tree", "TEDTOOLKIT_SURFACE_SUBDIVISION_TREE_REFERENCE");
}
