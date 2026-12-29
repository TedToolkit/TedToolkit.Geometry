using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PortableStitchTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    // solidcore-ops/tests/stitch.rs::sheets_sewn_across_a_wide_gap_pass_the_check_on_their_edge_tolerances
    [Test]
    [Arguments(.02)]
    [Arguments(.05)]
    [Arguments(.1)]
    public async Task Should_cover_the_widest_sewn_item_and_keep_the_second_stitch_stable(double tolerance)
    {
        var first = Square(0, 2);
        var second = Square(2 + .95 * tolerance, 2);
        var before = BodyTolerance(first);
        var sewn = BrepOperations.Sew([first, second], tolerance);
        await CheckJoinedSquares(sewn);
        var after = BodyTolerance(sewn.Body);
        if (tolerance > .04)
            await Assert.That(after).IsGreaterThan(before);
        else
            await Assert.That(after).IsGreaterThanOrEqualTo(before);
        var items = ItemTolerances(sewn.Body);
        await Assert.That(after).IsEqualTo(items[^1] * 1.01 / 1000);
        await Assert.That(items[0]).IsEqualTo(after);
        var seam = sewn.Body.Edges.Single(edge => edge.Uses!.Value.Length == 2);
        var gap = (2 + .95 * tolerance) - 2;
        await Assert.That(seam.Tolerance).IsGreaterThanOrEqualTo(gap);
        await Assert.That(seam.Tolerance).IsLessThan(gap * (1 + 1e-12));
        await Assert.That(sewn.Body.Vertices[seam.StartVertex!.Value].Tolerance).IsEqualTo(seam.Tolerance);
        await Assert.That(sewn.Body.Vertices[seam.EndVertex!.Value].Tolerance).IsEqualTo(seam.Tolerance);
        var reversed = BrepOperations.Sew([second, first], tolerance);
        await CheckJoinedSquares(reversed);
        await Assert.That(BodyTolerance(reversed.Body)).IsEqualTo(after);
        await Assert.That(ItemTolerances(reversed.Body).SequenceEqual(items)).IsTrue();

        var again = BrepOperations.Stitch(sewn.Body, tolerance);
        await CheckJoinedSquares(again);
        await Assert.That(BodyTolerance(again.Body)).IsEqualTo(after);
        await Assert.That(ItemTolerances(again.Body).SequenceEqual(items)).IsTrue();
        await Assert.That(again.OpenEdges.SequenceEqual(sewn.OpenEdges)).IsTrue();
        await Assert.That(BodyTolerance(first)).IsEqualTo(before);
        await Assert.That(BodyTolerance(second)).IsEqualTo(before);
        await Assert.That(first.Edges.Length).IsEqualTo(4);
        await Assert.That(second.Edges.Length).IsEqualTo(4);
    }

    // The two boundary lines are separated, but the retained one is inside the
    // opposite chart. The over-limit side bound fails the face-distance gate.
    [Test]
    public async Task Should_decline_a_wide_side_bound_on_overlapping_planar_charts()
    {
        var sewn = BrepOperations.Sew([Square(0, 2), Square(2 - .019, 2)], .02);
        await Assert.That(sewn.Body.Edges.Length).IsEqualTo(7);
        var seam = sewn.Body.Edges.Single(edge => edge.Uses!.Value.Length == 2);
        await Assert.That(BodyTolerance(sewn.Body)).IsGreaterThan(Brep.DefaultTolerance);
        await Assert.That(seam.Tolerance).IsEqualTo(BodyTolerance(sewn.Body));
    }

    // The stitch distance still decides which edges are eligible before any tolerance growth.
    [Test]
    public async Task Should_only_sew_the_half_unit_gap_when_the_request_exceeds_it()
    {
        var first = Square(0, 10);
        var second = Square(10.5, 10);
        var apart = BrepOperations.Sew([first, second], .1);
        await Assert.That(apart.IsClosed).IsFalse();
        await Assert.That(apart.Body.Faces.Length).IsEqualTo(2);
        await Assert.That(apart.Body.Edges.Length).IsEqualTo(8);
        await Assert.That(apart.OpenEdges.Select(id => id.Index).SequenceEqual(Enumerable.Range(0, 8))).IsTrue();
        await Assert.That(BodyTolerance(apart.Body)).IsEqualTo(BodyTolerance(first));
        await Assert.That(BrepOperations.Check(apart.Body, BrepValidationLevel.Full, BrepToleranceScope.Stitched).IsValid).IsTrue();

        var joined = BrepOperations.Sew([first, second], 1);
        await CheckJoinedSquares(joined);
        var edges = joined.Body.Edges;
        var seam = Enumerable.Range(0, edges.Length)
            .Single(i => InsideGap(edges[i].StartVertex!.Value) && InsideGap(edges[i].EndVertex!.Value));
        await Assert.That(joined.OpenEdges.Contains(new(seam))).IsFalse();

        bool InsideGap(int index) => joined.Body.Vertices[index].Point.X is >= 10 and <= 10.5;
    }

    [Test]
    [Arguments("face")]
    [Arguments("edge")]
    [Arguments("vertex")]
    public async Task Should_cover_a_preexisting_tolerance_starting_at_the_ratio_limit(string kind)
    {
        var sheet = Square(0, 2);
        var before = BodyTolerance(sheet);
        var threshold = 1000 * before;
        foreach (var value in new[] { Math.BitDecrement(threshold), threshold, Math.BitIncrement(threshold) })
        {
            var source = kind switch
            {
                "face" => sheet with { Faces = sheet.Faces.SetItem(0, sheet.Faces[0] with { Tolerance = value }) },
                "edge" => sheet with { Edges = sheet.Edges.SetItem(0, sheet.Edges[0] with { Tolerance = value }) },
                _ => sheet with { Vertices = sheet.Vertices.SetItem(0, sheet.Vertices[0] with { Tolerance = value }) },
            };
            var original = ItemTolerances(source);
            var result = BrepOperations.Stitch(source, 1e-6).Body;
            var expected = value < threshold ? before : value * 1.01 / 1000;
            await Assert.That(BodyTolerance(result)).IsEqualTo(expected);
            var wanted = value < threshold ? original : original.Select(t => Math.Max(t, expected)).ToArray();
            await Assert.That(ItemTolerances(result).SequenceEqual(wanted)).IsTrue();
            await Assert.That(ItemTolerances(source).SequenceEqual(original)).IsTrue();
            await Assert.That(BodyTolerance(source)).IsEqualTo(before);
        }
    }

    [Test]
    public async Task Should_preserve_an_explicitly_exact_sheet_when_no_seam_needs_cover()
    {
        var sheet = Square(0, 2) with { Tolerance = 0 };
        var result = BrepOperations.Stitch(sheet, 1e-6);
        await Assert.That(BodyTolerance(result.Body)).IsEqualTo(0d);
        await Assert.That(ItemTolerances(result.Body).All(t => t == 0)).IsTrue();
    }

    // #31023. The loose square uses the model-space sides on the same [-10,10] plane as the native case.
    [Test]
    public async Task Should_keep_the_tightest_body_zone_in_either_sheet_order()
    {
        var tight = Square(0, 1);
        var plane = new PlanarSurface3d(default, X, Y).CreatePatch(new(-10, -10, 10, 10));
        Point3d[] corners = [new(1, 0, 0), new(2, 0, 0), new(2, 1, 0), new(1, 1, 0)];
        ImmutableArray<ICurve3d> loop = [.. Enumerable.Range(0, 4).Select(i =>
            new LineSegment3d(corners[i], corners[(i + 1) % 4]))];
        var loose = BrepConverter.ToRecord(BrepPrimitives.CreateTrimmedSurfaceSheet(plane, [loop], .01));
        await Assert.That(BodyTolerance(tight)).IsLessThan(BodyTolerance(loose));
        var forward = await SewInOrder(tight, loose);
        var reverse = await SewInOrder(loose, tight);
        await Assert.That(BodyTolerance(forward)).IsEqualTo(BodyTolerance(reverse));
        await Assert.That(BodyTolerance(forward)).IsLessThan(1e-4);
        await Assert.That(ItemTolerances(forward).SequenceEqual(ItemTolerances(reverse))).IsTrue();
        await Assert.That(BodyTolerance(loose)).IsEqualTo(.01);

        async Task<BrepRecord> SewInOrder(BrepRecord a, BrepRecord b)
        {
            var gathered = BrepOperations.Gather([a, b]);
            await Assert.That(BodyTolerance(gathered)).IsEqualTo(BodyTolerance(tight));
            var original = ItemTolerances(a).Concat(ItemTolerances(b)).Order();
            await Assert.That(ItemTolerances(gathered).SequenceEqual(original)).IsTrue();
            var result = BrepOperations.Sew([a, b], 1e-6);
            await CheckJoinedSquares(result, BrepToleranceScope.Body);
            return result.Body;
        }
    }

    private static BrepRecord Square(double x, double size) =>
        BrepConverter.ToRecord(Sheet(new(x, 0, 0), X, Y, size, size));

    private static double BodyTolerance(BrepRecord record) => record.Tolerance ?? Brep.DefaultTolerance;

    private static double[] ItemTolerances(BrepRecord record) => record.Faces.Select(f => f.Tolerance)
        .Concat(record.Edges.Select(e => e.Tolerance)).Concat(record.Vertices.Select(v => v.Tolerance)).Order().ToArray();

    private static async Task CheckJoinedSquares(BrepSewResult sewn, BrepToleranceScope scope = BrepToleranceScope.Stitched)
    {
        await Assert.That(sewn.IsClosed).IsFalse();
        var body = sewn.Body;
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((2, 7, 6));
        await Assert.That(sewn.OpenEdges.Length).IsEqualTo(6);
        var oneUse = Enumerable.Range(0, body.Edges.Length).Where(i => body.Edges[i].Uses!.Value.Length == 1);
        await Assert.That(sewn.OpenEdges.Select(id => id.Index).SequenceEqual(oneUse)).IsTrue();
        var report = BrepOperations.Check(body, BrepValidationLevel.Full, scope);
        await Assert.That(report.IsValid).IsTrue().Because($"Stitch findings: {string.Join(", ", report.Findings)}");
    }

    [Test]
    public async Task Should_gather_each_referenced_record_once_with_distinct_topology()
    {
        var native = await ReadNative();
        var first = BrepConverter.ToRecord(Sheet(default, X, Y, 1, 1));
        var second = BrepConverter.ToRecord(Sheet(new(1, 0, 0), X, Y, 1, 1));
        var result = BrepOperations.Gather([first, second, first]);
        var open = BrepOperations.GetOpenEdges(result);
        await CheckResult(native, "gather", new(result, false, open));
        for (var i = 0; i < open.Length; i++)
            await Assert.That(open[i].Index).IsEqualTo((int)native["gather-open"][i + 1]);
        var equalButDistinct = BrepOperations.Gather([first, first with { }]);
        await Assert.That(equalButDistinct.Faces.Length).IsEqualTo(2);
        await Assert.That(first.Edges.Length).IsEqualTo(4);
    }

    [Test]
    [Arguments("pair", 1d)]
    [Arguments("over-gap", 1.0001)]
    public async Task Should_use_the_exact_supplied_tolerance_and_return_edge_ids_in_record_order(string key, double nextX)
    {
        var first = BrepConverter.ToRecord(Sheet(default, X, Y, 1, 1));
        var next = BrepConverter.ToRecord(Sheet(new(nextX, 0, 0), X, Y, 1, 1));
        var result = BrepOperations.Sew([first, next], .000075);
        await CheckResult(await ReadNative(), key, result);
        await Assert.That(first.Edges.Length).IsEqualTo(4);
        await Assert.That(next.Edges.Length).IsEqualTo(4);
    }

    [Test]
    [Arguments("cap", false)]
    [Arguments("partition-cap", true)]
    public async Task Should_close_a_cap_onto_cube_edges_and_keep_preexisting_partitions(string key, bool partition)
    {
        var solid = Box(default, 10);
        if (partition)
            solid = WithInteriorPartition(solid, Box(new(3, 3, 3), 4));
        var parts = new List<BrepRecord> { BrepConverter.ToRecord(solid) };
        parts.AddRange(Cap().Select(BrepConverter.ToRecord));
        var assembled = BrepOperations.Gather(parts.ToArray());
        var captured = BrepOperations.StitchWithHistory(assembled, 1e-6);
        var result = captured.Sewn;
        await CheckResult(await ReadNative(), key, result);
        await Assert.That(assembled.Faces.Length).IsEqualTo(partition ? 17 : 11);
        await Assert.That(result.OpenEdges.IsEmpty).IsTrue();
        await Assert.That(BrepConverter.ToKernel(result.Body).GetVolume()).IsEqualTo(1500).Within(1e-6);
        captured.History.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length),
            [new(assembled.Faces.Length, assembled.Edges.Length)]);
        var origins = captured.History.Faces.Select(face => face.Origins.Single()).ToArray();
        var input = BrepConverter.ToKernel(assembled);
        var covered = Enumerable.Range(0, solid.Faces.Length).Single(i =>
            input.TryGetFaceParametersAtPoint(new(i), new(2, 2, 10), 1e-9, out _));
        await Assert.That(origins.Contains(BrepHistoryFaceOrigin.Face(0, covered))).IsFalse();
        await Assert.That(origins.Select(origin => origin.Index).SequenceEqual(Enumerable.Range(0, assembled.Faces.Length)
            .Where(i => i != covered))).IsTrue();
        await Assert.That(captured.History.Edges.Count(edge => edge.Origins.Length > 1)).IsGreaterThan(0);
        var tagged = new BrepProvenance(input);
        for (var i = 0; i < input.Faces.Length; i++)
            tagged = tagged.WithFace(new(i), new SourceTags([i]));
        for (var i = 0; i < input.Edges.Length; i++)
            tagged = tagged.WithEdge(new(i), new SourceTags([i]));
        var (sewn, closed) = BrepStitcher.StitchWithProvenance(tagged, 1e-6);
        await Assert.That(closed).IsTrue();
        for (var i = 0; i < sewn.Body.Faces.Length; i++)
            await Assert.That(sewn.GetFace<SourceTags>(new(i))!.Ids.Single()).IsEqualTo(origins[i].Index);
        for (var i = 0; i < sewn.Body.Edges.Length; i++)
        {
            var expected = captured.History.Edges[i].Origins.OfType<BrepHistoryEdgeOrigin.Edge>().Select(edge => edge.EdgeIndex);
            await Assert.That(sewn.GetEdge<SourceTags>(new(i))!.Ids.SequenceEqual(expected)).IsTrue();
        }
    }

    private sealed record SourceTags(ImmutableArray<int> Ids) : IBrepProvenance<SourceTags>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 53;
        public SourceTags Split(SourceTags? child) => Merge(child);
        public SourceTags Merge(SourceTags? survivor) => survivor is null
            ? this : new([..Ids.Concat(survivor.Ids).Distinct().Order()]);
        public SourceTags Coincident(SourceTags? survivor) => Merge(survivor);
    }

    [Test]
    public async Task Should_keep_the_four_spine_edges_where_a_partition_already_meets_the_outer_wall()
    {
        var cube = Box(default, 10);
        var right = Enumerable.Range(0, cube.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => cube.GetFaceBounds(id).Min.X > 9.999);
        var partitioned = BrepPrimitives.CreateNonManifoldLinearSweep(cube, new(cube, faces: [right]), X, 10);
        var parts = new List<BrepRecord> { BrepConverter.ToRecord(partitioned) };
        parts.AddRange(Cap().Select(BrepConverter.ToRecord));
        var result = BrepOperations.Sew(parts.ToArray(), 1e-6);
        var body = BrepConverter.ToKernel(result.Body);
        await CheckResult(await ReadNative(), "neighbor-cap", result);
        var spines = Enumerable.Range(0, body.Edges.Length).Count(i => body.GetRadialEdgeUses(new(i)).Length > 2);
        await Assert.That(spines).IsEqualTo(4);
        await Assert.That(result.OpenEdges.IsEmpty).IsTrue();
        await Assert.That(body.GetVolume()).IsEqualTo(2500).Within(1e-6);
    }

    [Test]
    public async Task Should_sew_independent_faces_to_a_closed_manifold_shell()
    {
        var faces = Cap().Append(Sheet(new(0, 0, 10), X, Y, 10, 10)).Select(BrepConverter.ToRecord).ToArray();
        var result = BrepOperations.Sew(faces, 1e-6);
        var body = BrepConverter.ToKernel(result.Body);
        await Assert.That(result.IsClosed).IsTrue();
        await Assert.That(result.OpenEdges.IsEmpty).IsTrue();
        await Assert.That(body.Edges.Length).IsEqualTo(12);
        await Assert.That(body.Vertices.Length).IsEqualTo(8);
        await Assert.That(body.GetVolume()).IsEqualTo(500).Within(1e-7);
    }

    [Test]
    public async Task Should_fill_the_pocket_closed_by_a_lid()
    {
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(3, 3, 5)), 4, 4, 6);
        var pocket = Brep.Boolean(Box(default, 10), cutter, BrepBooleanOperation.Difference);
        await Assert.That(pocket.GetVolume()).IsEqualTo(920).Within(1e-6);
        var lid = Sheet(new(3, 3, 10), X, Y, 4, 4);
        var result = BrepOperations.Sew([BrepConverter.ToRecord(pocket), BrepConverter.ToRecord(lid)], 1e-6);
        await CheckResult(await ReadNative(), "lid", result);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_assign_detached_components_to_the_region_closed_by_the_lid(bool cap)
    {
        var native = await SolidCoreReference.ReadObservations("automatic_region_assignment", "TEDTOOLKIT_AUTOMATIC_REGION_ASSIGNMENT_REFERENCE");
        var expected = native[cap ? "closed-pocket" : "open-pocket"];
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(3, 3, 5)), 4, 4, 6);
        var pocket = Brep.Boolean(Box(default, 10), cutter, BrepBooleanOperation.Difference);
        var points = new[] { new Point3d(4, 4, 8), new Point3d(11, 4, 8) };
        var wires = new[] { new Point3d(4, 5, 8), new Point3d(11, 5, 8) };
        var parts = new List<Brep> { pocket };
        foreach (var point in points)
            parts.Add(new([new(point)], [], [], [], [new(new(0), [], [], new(0))], [new(true, [new(0)])]));
        foreach (var start in wires)
        {
            var end = start.Along(Y, 1);
            parts.Add(new([new(start), new(end)], [new(new LineSegment3d(start, end), new(0, 1), new(0), new(1))], [],
                [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]));
        }
        if (cap)
            parts.Add(Sheet(new(3, 3, 10), X, Y, 4, 4));
        var source = BrepStitcher.Compose(parts.ToArray(), preserveRadialOrder: true);
        var (sewn, closed) = BrepStitcher.StitchAtTolerance(source, 1e-6);
        var body = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(sewn), validateTopology: true);

        await Assert.That(closed).IsEqualTo(expected[0] == 1);
        await Assert.That(body.Regions.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.Shells.Length).IsEqualTo((int)expected[2]);
        var shells = body.Shells.ToArray();
        for (var i = 0; i < points.Length; i++)
        {
            var coordinate = points[i];
            var pointShell = shells.Single(shell => shell.Vertex is { } id && body.GetVertex(id).Point == coordinate);
            var start = wires[i];
            var wireShell = shells.Single(shell => shell.Faces.IsEmpty && !shell.WireEdges.IsEmpty &&
                body.GetVertex(body.GetEdge(shell.WireEdges[0]).StartVertex!.Value).Point == start);
            var offset = 3 + 4 * i;
            await CheckOwner(pointShell, offset);
            await CheckOwner(wireShell, offset + 2);
        }
        await Assert.That(body.GetVolume()).IsEqualTo(cap ? 1000 : 920).Within(1e-6);
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);

        async Task CheckOwner(BrepShell shell, int offset)
        {
            var owner = body.GetRegion(shell.Region);
            await Assert.That(owner.IsExterior).IsEqualTo(expected[offset] == 1);
            await Assert.That(owner.IsVoid).IsEqualTo(expected[offset + 1] != 0);
        }
    }

    [Test]
    public async Task Should_discard_a_glue_trial_when_a_sheet_closes_no_space()
    {
        var cube = BrepConverter.ToRecord(Box(default, 10));
        var fin = BrepConverter.ToRecord(Sheet(new(0, 0, 10), Y, X.Scale(-1), 10, 3));
        var source = BrepOperations.Gather([cube, fin]);
        var captured = BrepOperations.StitchWithHistory(source, 1e-6);
        var result = captured.Sewn;
        await CheckResult(await ReadNative(), "fin", result);
        await Assert.That(BrepConverter.ToKernel(result.Body).GetVolume()).IsEqualTo(1000).Within(1e-6);
        for (var i = 0; i < source.Edges.Length; i++)
            await Assert.That(captured.History.Edges[i].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, i));
    }

    [Test]
    public async Task Should_refuse_an_interior_sheet_and_keep_a_sphere_seam_closed()
    {
        var native = await ReadNative();
        var cube = BrepConverter.ToRecord(Box(default, 10));
        var inside = Sheet(new(0, 0, 10), Y, X.Subtract(Z).Scale(1 / Math.Sqrt(2)), 10, 3);
        await Assert.That(native["interior"].Single()).IsEqualTo(1);
        await Assert.That(() => BrepOperations.Sew([cube, BrepConverter.ToRecord(inside)], 1e-6)).Throws<NotSupportedException>();
        var sphere = BrepConverter.ToRecord(BrepPrimitives.CreateSphere(Frame3d.Identity, 2));
        await Assert.That(BrepOperations.GetOpenEdges(sphere).Length).IsEqualTo((int)native["sphere-open"][0]);
        await Assert.That(native["invalid"][0]).IsEqualTo(1);
        await Assert.That(() => BrepOperations.Gather([])).Throws<ArgumentException>();
        await Assert.That(native["invalid"][1]).IsEqualTo(1);
        await Assert.That(() => BrepOperations.Sew([cube], 0)).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task CheckResult(IReadOnlyDictionary<string, double[]> native, string key, BrepSewResult result)
    {
        var row = native[key];
        var body = BrepConverter.ToKernel(result.Body);
        await Assert.That(result.IsClosed).IsEqualTo(row[0] == 1);
        await Assert.That(body.Faces.Length).IsEqualTo((int)row[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)row[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)row[3]);
        await Assert.That(body.GetMaterialCensus().SolidCount).IsEqualTo((int)row[4]);
        if (row[5] >= 0)
            await Assert.That(body.GetVolume()).IsEqualTo(row[5]).Within(1e-6);
        var open = BrepOperations.GetOpenEdges(result.Body);
        var expectedOpen = (int)native[$"{key}-open"][0];
        if (expectedOpen >= 0)
            await Assert.That(result.OpenEdges.Length).IsEqualTo(expectedOpen);
        await Assert.That(open.SequenceEqual(result.OpenEdges)).IsTrue();
        var last = -1;
        foreach (var edge in open)
        {
            await Assert.That(edge.Index).IsGreaterThan(last);
            await Assert.That(body.IsLaminaEdge(edge)).IsTrue();
            last = edge.Index;
        }
    }

    private static Brep WithInteriorPartition(Brep outer, Brep inner)
    {
        var assembly = BrepStitcher.Gather([outer, inner]);
        var regions = assembly.Regions.ToArray();
        var shells = assembly.Shells.ToArray();
        var outside = regions[0].Shells.ToArray();
        var partition = outside[1];
        shells[partition.Index] = new(new(1), shells[partition.Index].Faces.ToArray());
        regions[0] = new(true, [outside[0]]);
        regions[1] = new(false, [.. regions[1].Shells, partition]);
        return new(assembly.Vertices.ToArray(), assembly.Edges.ToArray(), assembly.Loops.ToArray(),
            assembly.Faces.ToArray(), shells, regions);
    }

    private static Brep Box(Point3d position, double side) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(position.OffsetFrom(default)), side, side, side);

    private static Brep Sheet(Point3d origin, Vector3d u, Vector3d v, double width, double height) =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(origin, u, v), new(0, 0, width, height));

    private static Brep[] Cap() =>
    [
        Sheet(new(0, 0, 10), X, Z, 10, 5), Sheet(new(0, 10, 10), X, Z, 10, 5),
        Sheet(new(0, 0, 10), Y, Z, 10, 5), Sheet(new(10, 0, 10), Y, Z, 10, 5),
        Sheet(new(0, 0, 15), X, Y, 10, 10),
    ];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("portable_stitch", "TEDTOOLKIT_PORTABLE_STITCH_REFERENCE");
}
