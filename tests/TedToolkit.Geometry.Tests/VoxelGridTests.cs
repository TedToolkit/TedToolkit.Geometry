namespace TedToolkit.Geometry.Tests;

internal sealed class VoxelGridTests
{
    private static readonly Bounds3d Unit = new(0, 0, 0, 1, 1, 1);
    private static readonly Vector3d X = new(1, 0, 0);

    // solidcore-kernel/src/geom/hash_table.rs::map_point_and_bbox (SCX 148).
    [Test]
    public async Task Should_clamp_each_outside_coordinate_to_the_nearest_boundary_voxel()
    {
        var grid = new VoxelGrid3d<int>(Unit, 4, 2, 1);
        var interior = grid.GetVoxelIndex(new(.6, .7, .5), out var outside);
        await Assert.That(interior).IsEqualTo(new VoxelIndex(2, 1, 0));
        await Assert.That(outside).IsFalse();
        await Assert.That(grid.GetVoxelBounds(interior)).IsEqualTo(new Bounds3d(.5, .5, 0, .75, 1, 1));
        foreach (var x in new[] { -.1, -.3, -2d })
        {
            var cell = grid.GetVoxelIndex(new(x, .1, .1), out outside);
            await Assert.That(cell).IsEqualTo(new VoxelIndex(0, 0, 0));
            await Assert.That(outside).IsTrue();
        }

        var mixed = grid.GetVoxelIndex(new(.6, -5, 3), out outside);
        await Assert.That(mixed).IsEqualTo(new VoxelIndex(2, 0, 0));
        await Assert.That(outside).IsTrue();
        var past = grid.GetVoxelIndex(new(9, .1, .1), out outside);
        await Assert.That(past).IsEqualTo(new VoxelIndex(3, 0, 0));
        await Assert.That(outside).IsTrue();
    }

    [Test]
    public async Task Should_match_native_layout_address_clamping_and_registration_order()
    {
        var native = await Native();
        var construction = native["construction"];
        var bounds = new Bounds3d(0, 0, 0, 2, 4, 6);
        var shaped = new VoxelGrid3d<int>(bounds, 2, 4, 3);
        await Assert.That(shaped.CellSize).IsEqualTo(new Vector3d(construction[0], construction[1], construction[2]));
        await Assert.That(shaped.Dimensions).IsEqualTo(new VoxelIndex(2, 4, 3));
        await Assert.That(shaped.GetElementIndices(new(1, 3, 2)).Length == 0).IsEqualTo(construction[3] == 1);
        await Assert.That(construction[4..]).IsEquivalentTo(new double[] { 1, 1, 1 });
        await Assert.That(() => shaped.GetVoxelBounds(new(2, 0, 0))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new VoxelGrid3d<int>(bounds, 0, 1, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new VoxelGrid3d<int>(bounds, int.MaxValue, 2, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new VoxelGrid3d<int>(Bounds3d.Unbounded, 1, 1, 1)).Throws<ArgumentException>();
        await Assert.That(() => new VoxelGrid3d<int>(new Bounds3d(default(Point3d)), 1, 1, 1)).Throws<ArgumentException>();

        var item = new Bounds3d(.1, .1, .1, .4, .2, .1);
        VoxelGridElement<int>[] entries = [new(item, 7)];
        var grid = Create(4, entries);
        entries[0] = new(item, 9);
        foreach (var (name, point) in new (string, Point3d)[]
        {
            ("address-interior", new(.3, .6, .99)),
            ("address-maximum", new(1, 1, 1)),
            ("address-clamped", new(-5, 2, .5)),
        })
        {
            var row = native[name];
            await Assert.That(grid.GetVoxelIndex(point, out var outside)).IsEqualTo(Index(row));
            await Assert.That(outside).IsEqualTo(row[3] == 1);
        }

        var box = native["voxel-box"];
        await Assert.That(grid.GetVoxelBounds(new(1, 2, 3))).IsEqualTo(new Bounds3d(box[0], box[1], box[2], box[3], box[4], box[5]));
        var registration = native["registration"];
        var covered = grid.EnumerateVoxels(item);
        await Assert.That(covered.SequenceEqual([Index(registration), Index(registration, 3)])).IsTrue();
        await Assert.That(grid.GetElementIndices(new(1, 0, 0)).SequenceEqual([(int)registration[6]])).IsTrue();
        await Assert.That(grid.Elements[0].Value).IsEqualTo((int)registration[7]);
        await Assert.That(grid.GetElementIndices(new(2, 0, 0)).Length == 0).IsEqualTo(registration[8] == 1);
    }

    [Test]
    public async Task Should_match_native_negative_direction_batches_and_keep_ray_state_independent()
    {
        var native = await Native();
        var grid = Create(4, Item(1, .1, .4, .4, .2, .6, .6), Item(2, .6, .45, .45, .7, .55, .55));
        var first = grid.BeginRayTraversal(new(2, .5, .5), new(-3, 0, 0))!;
        var second = grid.BeginRayTraversal(new(2, .5, .5), new(-7, 0, 0))!;
        await CheckStart(first, native["ray-start"]);
        await CheckStart(second, native["ray-start"]);
        await CheckStep(first, native["ray-first"]);
        await CheckStep(second, native["ray-first"]);
        await CheckStep(second, native["ray-last"]);
        await CheckStep(first, native["ray-last"]);
        await Assert.That(first.CurrentVoxel).IsNull();
        await Assert.That(native["ray-ended"][0]).IsEqualTo(1);
        await Assert.That(first.TryMoveNext(out var ended)).IsFalse();
        await Assert.That(ended.Length).IsEqualTo(0);
        await Assert.That(grid.BeginRayTraversal(new(2, 2, 2), X) is null).IsEqualTo(native["ray-miss"][0] == 1);
        await Assert.That(grid.BeginRayTraversal(new(2, .5, .5), X)).IsNull();
        await Assert.That(native["ray-short"][0]).IsEqualTo(1);
        await Assert.That(() => grid.BeginRayTraversal(default, new(1e-7, 0, 0))).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_match_native_batch_sorting_ties_and_entry_distance_limit()
    {
        var native = await Native();
        var grid = Create(1, Item(10, .4, .4, .4, .8, .6, .6), Item(11, .2, .4, .4, .7, .6, .6),
            Item(12, .4, .4, .4, .5, .6, .6));
        var start = new Point3d(-1, .5, .5);
        await CheckStep(grid.BeginRayTraversal(start, X)!, native["ray-sorted"]);
        await CheckStep(grid.BeginRayTraversal(start, X)!, native["ray-distance-limit"], 1.3);
    }

    [Test]
    public async Task Should_match_native_inside_origin_deduplication_and_clamped_element_registration()
    {
        var native = await Native();
        var grid = Create(4, Item(20, .2, .4, .4, .8, .6, .6));
        var ray = grid.BeginRayTraversal(new(.45, .5, .5), X)!;
        await CheckStart(ray, native["inside-start"]);
        await CheckStep(ray, native["inside-first"]);
        await CheckStep(ray, native["inside-exit"]);

        var outside = Create(4, Item(30, 1.2, .4, .4, 1.5, .6, .6));
        await CheckStep(outside.BeginRayTraversal(new(-1, .5, .5), X)!, native["outside-element"]);
    }

    [Test]
    public async Task Should_advance_through_large_voxels_and_retain_hits_in_tiny_ones()
    {
        var native = await Native();
        await Assert.That(native["stalled-native"][0]).IsEqualTo(1);
        var bounds = new Bounds3d(-1e-4, -1e-4, -1e-4, 1e300, 1.0001, 1.0001);
        var large = new VoxelGrid3d<int>(bounds, 10, 10, 10);
        var ray = large.BeginRayTraversal(new(1.000003, .5, .5), X)!;
        await Assert.That(ray.TryMoveNext(out _)).IsFalse();
        await Assert.That(ray.HasExited).IsTrue();
        await Assert.That(ray.EntryDistance).IsEqualTo(1e300);

        var tiny = new VoxelGrid3d<int>(new(0, 0, 0, 1e-10, 1e-10, 1e-10), 4, 4, 4,
            [Item(40, 1e-12, 0, 0, 2e-12, 1e-10, 1e-10)]);
        var hit = tiny.BeginRayTraversal(new(-1e-10, 5e-11, 5e-11), X)!;
        await Assert.That(hit.CurrentVoxel).IsEqualTo(new VoxelIndex(0, 2, 2));
        await Assert.That(hit.TryMoveNext(out var hits)).IsTrue();
        await Assert.That(hits.Single().Value).IsEqualTo(40);
    }

    [Test]
    [Arguments(-.5, 2.5, 1)]
    [Arguments(-.5, 1.5, 0)]
    public async Task Should_report_a_point_box_on_a_contact_cell_skipped_by_sequential_axis_steps(double x, double y, double contactX)
    {
        var grid = new VoxelGrid3d<int>(new(0, 0, 0, 2, 2, 2), 2, 2, 2, [Item(50, contactX, 1, .5, contactX, 1, .5)]);
        var ray = grid.BeginRayTraversal(new(x, y, .5), new(1, -1, 0))!;
        await Assert.That(ray.TryMoveNext(out var hits)).IsTrue();
        var hit = hits.Single();
        await Assert.That(hit.Distances.Length).IsEqualTo(0);
        await Assert.That(hit.Distances.Min).IsEqualTo((contactX - x) * Math.Sqrt(2)).Within(1e-14);
        await Assert.That(ray.TryMoveNext(out _)).IsFalse();
    }

    [Test]
    public async Task Should_visit_the_same_boxes_as_independent_line_clipping()
    {
        var random = new Random(345);
        var items = Enumerable.Range(0, 24).Select(i =>
        {
            var p = new Point3d(.75 * random.NextDouble(), .75 * random.NextDouble(), .75 * random.NextDouble());
            return Item(i, p.X, p.Y, p.Z, p.X + .25 * random.NextDouble(), p.Y + .25 * random.NextDouble(),
                p.Z + .25 * random.NextDouble());
        }).ToArray();
        var grid = new VoxelGrid3d<int>(Unit, 5, 4, 6, items);
        for (var i = 0; i < 32; i++)
        {
            var origin = new Point3d(i % 2 == 0 ? -1 : 2, random.NextDouble(), random.NextDouble());
            var d = new Vector3d(i % 2 == 0 ? 1 : -1, .8 * (random.NextDouble() - .5), .8 * (random.NextDouble() - .5));
            d.TryGetLengthAndDirection(out _, out var unit);
            var expected = new Dictionary<int, ParameterInterval>();
            foreach (var element in items)
                if (element.Bounds.TryGetLineCrossings(origin, unit, out var count, out var interval) && count != 0 && interval.Max >= 0)
                    expected.Add(element.Value, interval);
            var ray = grid.BeginRayTraversal(origin, d);
            while (ray is not null && ray.TryMoveNext(out var hits))
                foreach (var hit in hits)
                {
                    await Assert.That(expected.Remove(hit.ElementIndex, out var interval)).IsTrue();
                    await Assert.That(hit.Distances.Min).IsEqualTo(interval.Min).Within(1e-12);
                    await Assert.That(hit.Distances.Max).IsEqualTo(interval.Max).Within(1e-12);
                }
            await Assert.That(expected.Count).IsEqualTo(0);
        }
    }

    private static VoxelGrid3d<int> Create(int size, params VoxelGridElement<int>[] items) =>
        new(Unit, size, size, size, items);

    private static VoxelGridElement<int> Item(int id, double x0, double y0, double z0, double x1, double y1, double z1) =>
        new(new(x0, y0, z0, x1, y1, z1), id);

    private static VoxelIndex Index(double[] row, int start = 0) =>
        new((int)row[start], (int)row[start + 1], (int)row[start + 2]);

    private static async Task CheckStart(VoxelGrid3d<int>.RayTraversal ray, double[] row)
    {
        await Assert.That(ray.CurrentVoxel).IsEqualTo(Index(row));
        await Assert.That(ray.EntryDistance).IsEqualTo(row[3]).Within(1e-14);
    }

    private static async Task CheckStep(VoxelGrid3d<int>.RayTraversal ray, double[] row, double limit = double.PositiveInfinity)
    {
        await Assert.That(ray.TryMoveNext(out var hits, limit)).IsEqualTo(row[1] > 0);
        await Assert.That(ray.HasExited).IsEqualTo(row[0] == 1);
        await Assert.That(hits.Length).IsEqualTo((int)row[1]);
        for (var i = 0; i < hits.Length; i++)
        {
            var start = 2 + 4 * i;
            var hit = hits[i];
            await Assert.That(hit.ElementIndex).IsEqualTo((int)row[start]);
            await Assert.That(hit.Value).IsEqualTo((int)row[start + 1]);
            await Assert.That(hit.Distances.Min).IsEqualTo(row[start + 2]).Within(1e-14);
            await Assert.That(hit.Distances.Max).IsEqualTo(row[start + 3]).Within(1e-14);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("voxel_grid", "TEDTOOLKIT_VOXEL_GRID_REFERENCE");
}
