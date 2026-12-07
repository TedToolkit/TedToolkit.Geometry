namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceVoxelGridTests
{
    private static readonly Bounds2d Chart = new(0, 0, 1, 1);
    private static readonly Bounds3d Space = new(-1, -1, -1, 2, 2, 4);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    public async Task Should_match_the_native_patch_midpoint_and_separate_registered_and_leaf_bounds()
    {
        var native = await Native();
        var plane = PlaneAt(0);
        var bounds = plane.GetControlNetBounds(1e-5);
        var tree = SpatialTree<SurfaceSubdivisionData>.FromHierarchy(Leaf(plane, Chart, bounds));
        tree.Owner = plane;
        var patches = SurfaceGridPatch<int>.ExpandHierarchy(3, plane, tree, .05);
        var grid = BuildGrid(patches);
        await CheckLeaf(grid.Elements[0], native["plane-leaf"]);
        await Assert.That(grid.Elements.Length).IsEqualTo(1);
        await Assert.That(ReferenceEquals(grid.Elements[0].Value.Surface, plane)).IsTrue();
        var first = grid.GetVoxelIndex(grid.Elements[0].Bounds.Min, out _);
        await Assert.That(grid.GetElementIndices(first).SequenceEqual([0])).IsTrue();
        await Assert.That(() => SurfaceGridPatch<int>.ExpandHierarchy(3, PlaneAt(1), tree, .05)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_expand_only_the_eligible_bezier_nodes_in_the_tree()
    {
        var native = await Native();
        var plane = PlaneAt(0);
        var left = new Bounds2d(0, 0, .5, 1);
        var right = new Bounds2d(.5, 0, 1, 1);
        var inside = Leaf(plane, left, new(0, 0, 0, .5, 1, 0));
        var outside = Leaf(plane, right, new(.5, 0, 0, 1, 1, 0), SurfaceNodeClassification.Outside);
        var root = SpatialTreeNode<SurfaceSubdivisionData>.Join(inside, outside, data: Data(plane, Chart, SurfaceSplitAxis.U));
        var tree = SpatialTree<SurfaceSubdivisionData>.FromHierarchy(root);
        var grid = BuildGrid(SurfaceGridPatch<int>.ExpandHierarchy(9, plane, tree, .05));
        await Assert.That(grid.Elements.Length).IsEqualTo(1);
        await CheckLeaf(grid.Elements[0], native["trimmed-leaf"]);
        await Assert.That(grid.FindNearestSurfaceHit(new(.75, .6, 2), new(0, 0, -1))).IsNull();
        var insideHit = grid.FindNearestSurfaceHit(new(.25, .6, 2), new(0, 0, -1))!.Value;
        await Assert.That(insideHit.Owner).IsEqualTo(9);
        await Assert.That(insideHit.SurfaceParameters.OffsetFrom(new(.25, .6)).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_use_the_left_partial_at_a_midpoint_knot()
    {
        var fold = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0),
            new(1, 0, 1), new(1, 1, 1)], [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var patch = SurfaceGridPatch<int>.FromLeafData(11, fold, Chart, fold.GetControlNetBounds(),
            fold.GetControlNetOrientedBounds(), fold.GetNormalDirectionBounds());
        await Assert.That(patch.Midpoint).IsEqualTo(new Point3d(.5, .5, 0));
        await Assert.That(patch.MidpointDerivativeU).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(patch.MidpointDerivativeV).IsEqualTo(new Vector3d(0, 1, 0));
        await Assert.That(patch.MidpointNormal).IsEqualTo(Z);
        await Assert.That(() => SurfaceGridPatch<int>.FromLeafData(11, fold, new(0, 0, 0, 1), patch.Bounds,
            patch.OrientedBounds, patch.NormalDirections)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    [Arguments("ray-nearest", .3, 3, -5, double.PositiveInfinity, 2)]
    [Arguments("ray-reverse", .3, -.75, 4, double.PositiveInfinity, 1)]
    [Arguments("ray-limit", .3, 3, -1, 1.9, 0)]
    [Arguments("ray-miss", 1.5, 3, -1, double.PositiveInfinity, 0)]
    public async Task Should_match_native_first_surface_contact_and_distance_limit(string name, double x, double z,
        double dz, double limit, int owner)
    {
        var native = await Native();
        var body = BuildGrid([.. Prepare(1, PlaneAt(0)), .. Prepare(2, PlaneAt(1))]);
        var hit = body.FindNearestSurfaceHit(new(x, .6, z), new(0, 0, dz), limit);
        await CheckHit(hit, native[name], owner, 1e-10);
    }

    [Test]
    public async Task Should_match_the_native_distance_and_normal_on_a_curved_patch()
    {
        var native = await Native();
        var bowl = new BSplineSurface(2, 2,
            [default, new(0, .5, 0), new(0, 1, 1), new(.5, 0, 0), new(.5, .5, 0), new(.5, 1, 1),
             new(1, 0, 1), new(1, .5, 1), new(1, 1, 2)],
            [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
        var body = BuildGrid(Prepare(7, bowl));
        var hit = body.FindNearestSurfaceHit(new(.4, .25, 3), new(0, 0, -1), tolerance: 1e-8);
        await CheckHit(hit, native["ray-curved"], 7, 1e-6);
        await Assert.That(hit!.Value.Point.Z).IsEqualTo(.2225).Within(1e-8);
    }

    [Test]
    public async Task Should_continue_after_rejecting_a_nearer_patch_hit()
    {
        var body = BuildGrid([.. Prepare(1, PlaneAt(0)), .. Prepare(2, PlaneAt(1))]);
        var hit = body.FindNearestSurfaceHit(new(.3, .6, 3), new(0, 0, -1),
            accept: (patch, uv) => patch.Owner != 2 || uv.X > .5);
        await Assert.That(hit!.Value.Owner).IsEqualTo(1);
        await Assert.That(hit.Value.Distance).IsEqualTo(3).Within(1e-12);
        await Assert.That(body.FindNearestSurfaceHit(new(.3, .6, 3), new(0, 0, -1), 2)).IsNull();
        await Assert.That(body.FindNearestSurfaceHit(new(.3, .6, 1), new(0, 0, -1), 0)).IsNull();
    }

    private static VoxelGrid3d<SurfaceGridPatch<int>> BuildGrid(ReadOnlySpan<VoxelGridElement<SurfaceGridPatch<int>>> elements) =>
        new(Space, 4, 4, 4, elements);

    private static VoxelGridElement<SurfaceGridPatch<int>>[] Prepare(int owner, BSplineSurface surface)
    {
        var tree = SpatialTree<SurfaceSubdivisionData>.FromHierarchy(Leaf(surface, Chart, surface.GetControlNetBounds(1e-5)));
        return SurfaceGridPatch<int>.ExpandHierarchy(owner, surface, tree, .01);
    }

    private static SpatialTreeNode<SurfaceSubdivisionData> Leaf(BSplineSurface surface, Bounds2d domain, Bounds3d bounds,
        SurfaceNodeClassification classification = SurfaceNodeClassification.Unknown)
    {
        var data = Data(surface, domain);
        data.Classification = classification;
        return new(bounds, data);
    }

    private static BezierSurfaceSubdivisionData Data(BSplineSurface surface, Bounds2d domain,
        SurfaceSplitAxis split = SurfaceSplitAxis.None) =>
        new(domain, surface.Extract(domain).GetControlNetOrientedBounds(), surface.GetNormalDirectionBounds(domain), split);

    private static BSplineSurface PlaneAt(double z) => new(1, 1, [new(0, 0, z), new(0, 1, z), new(1, 0, z), new(1, 1, z)],
        [0, 0, 1, 1], [0, 0, 1, 1]);

    private static async Task CheckLeaf(VoxelGridElement<SurfaceGridPatch<int>> entry, double[] row)
    {
        var patch = entry.Value;
        await Assert.That(patch.Owner).IsEqualTo((int)row[0]);
        await Assert.That(patch.ParameterBounds).IsEqualTo(new Bounds2d(row[1], row[2], row[3], row[4]));
        await Assert.That(patch.NormalDirections.Kind).IsEqualTo((PolarBoxKind)row[5]);
        await CheckPoint(patch.Bounds.Min, row, 6, 1e-12);
        await CheckPoint(patch.Bounds.Max, row, 9, 1e-12);
        await CheckPoint(entry.Bounds.Min, row, 12, 1e-12);
        await CheckPoint(entry.Bounds.Max, row, 15, 1e-12);
        await CheckPoint(patch.Midpoint, row, 18, 1e-12);
        await CheckPoint(patch.MidpointDerivativeU.AsPoint(), row, 21, 1e-12);
        await CheckPoint(patch.MidpointDerivativeV.AsPoint(), row, 24, 1e-12);
        await CheckPoint(patch.MidpointNormal.AsPoint(), row, 27, 1e-12);
    }

    private static async Task CheckHit(SurfaceGridRayHit<int>? hit, double[] row, int owner, double tolerance)
    {
        await Assert.That(hit.HasValue).IsEqualTo(row[0] == 1);
        if (hit is not { } result)
            return;
        await Assert.That(result.Owner).IsEqualTo(owner);
        await Assert.That(result.Distance).IsEqualTo(row[1]).Within(tolerance);
        await Assert.That(result.SurfaceParameters.OffsetFrom(new(row[2], row[3])).Length).IsLessThan(tolerance);
        await CheckPoint(result.Point, row, 4, tolerance);
        await CheckPoint(result.Normal.AsPoint(), row, 7, tolerance);
    }

    private static async Task CheckPoint(Point3d point, double[] row, int i, double tolerance) =>
        await Assert.That(point.OffsetFrom(new(row[i], row[i + 1], row[i + 2])).Length).IsLessThan(tolerance);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("surface_voxel_grid", "TEDTOOLKIT_SURFACE_VOXEL_GRID_REFERENCE");
}
