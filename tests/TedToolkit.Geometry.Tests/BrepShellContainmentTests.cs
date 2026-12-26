using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepShellContainmentTests
{
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    [Arguments(8)]
    public async Task Should_match_the_direct_parent_and_exterior_decisions(int index)
    {
        var native = (await CurvatureSampleReference.Read())["brep-shell-containment"];
        var body = MakeCavity(moved: index is 3 or 4, withIsland: index is 5 or 6);
        var exterior = body.GetRegion(new(0)).Shells[0];
        var outer = body.GetRegion(new(1)).Shells[0];
        var cavity = body.GetRegion(new(1)).Shells[1];
        var inner = index switch
        {
            2 => exterior,
            5 or 6 => body.GetRegion(new(2)).Shells[1],
            7 or 8 => new BrepShellId(body.Shells.Length),
            _ => cavity,
        };
        BrepShellId? parent = index switch
        {
            1 or 2 or 4 => null,
            5 => body.GetRegion(new(2)).Shells[0],
            _ => outer,
        };
        if (index == 7)
            body = AddProbeShell(body, new(2, 2, 2), new(3, 2, 2));
        else if (index == 8)
            body = AddProbeShell(body, new(15, 15, 15));
        await Assert.That(body.ClassifyShellContainment(inner, parent)).IsEqualTo((BrepShellContainment)(int)native[index]);
    }

    [Test]
    [Arguments(false, BrepSolidCheckStatus.Outward)]
    [Arguments(true, BrepSolidCheckStatus.InvalidShellContainment)]
    public async Task Should_reject_a_disconnected_spatial_cavity_before_volume(bool moved, BrepSolidCheckStatus expected)
    {
        var native = (await CurvatureSampleReference.Read())["brep-shell-containment-validity"];
        var body = MakeCavity(moved);
        await Assert.That(body.CheckTopology()).IsEmpty();
        var check = body.CheckOutwardSolid();
        await Assert.That(check.Status).IsEqualTo(expected);
        await Assert.That(check.IsOutward).IsEqualTo(native[moved ? 1 : 0] != 0);
        if (moved)
        {
            await Assert.That(check.Shell).IsEqualTo(body.GetRegion(new(1)).Shells[1]);
            await Assert.That(check.Volume).IsNull();
        }
        else
        {
            await Assert.That(check.Volume!.Value.Lower).IsLessThan(1720);
            await Assert.That(check.Volume.Value.Upper).IsGreaterThan(1720);
        }
    }

    [Test]
    public async Task Should_reject_an_open_parent_and_observe_cancellation()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3);
        var body = AddProbeShell(sheet, new(.5, .5, 1));
        await Assert.That(body.ClassifyShellContainment(new(1), new(0))).IsEqualTo(BrepShellContainment.Outside);
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => body.ClassifyShellContainment(new(1), null, cancellation.Token)).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_find_outer_shells_through_mates_with_the_inner_shells_listed_first()
    {
        var body = MakeCavity(moved: false, withIsland: true);
        var solidRegion = new BrepRegionId(1);
        var voidRegion = new BrepRegionId(2);
        var islandRegion = new BrepRegionId(3);
        var regions = body.Regions.ToArray();
        var outer = body.GetOuterShells();
        var solid = outer.GetValueOrDefault(solidRegion) == regions[1].Shells[0];
        var cavity = outer.GetValueOrDefault(voidRegion) == regions[2].Shells[0];
        var island = outer.GetValueOrDefault(islandRegion) == regions[3].Shells[0];
        regions[1] = new(false, [.. regions[1].Shells.ToArray().Reverse()]);
        regions[2] = new(false, [.. regions[2].Shells.ToArray().Reverse()], isVoid: true);
        var altered = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), body.Faces.ToArray(),
            body.Shells.ToArray(), regions, body.Tolerance);
        var reordered = altered.GetOuterShells();
        var same = outer.Count == reordered.Count && outer.All(pair => reordered.TryGetValue(pair.Key, out var found) && found == pair.Value);
        var reference = await CurvatureSampleReference.Read();
        await SurfaceControlNetEditTests.CheckValues([outer.Count, solid ? 1 : 0, cavity ? 1 : 0, island ? 1 : 0, same ? 1 : 0],
            reference["brep-outer-shells"], 0);
        await Assert.That(reordered.ContainsKey(new(0))).IsFalse();
        await Assert.That(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3).GetOuterShells().Count).IsEqualTo(0);
        await Assert.That(MakeCavity(moved: true).GetOuterShells().Count).IsEqualTo(2);

        var record = BrepConverter.ToRecord(altered);
        var reconstructed = BrepConverter.ToKernel(record, validateTopology: true);
        var matchedRecords = outer.All(pair => record.Shells[record.Regions[pair.Key.Index].Shells[0].Shell].Faces
            .Select(use => use.Face).ToHashSet().SetEquals(body.GetShell(pair.Value).Faces.ToArray().Select(use => use.Face.Index)));
        await SurfaceControlNetEditTests.CheckValues([1, matchedRecords ? 1 : 0], reference["brep-outer-shell-record"], 0);
        await Assert.That(reconstructed.GetMaterialCensus()).IsEqualTo((2, 1));
    }

    [Test]
    [Arguments(false, "rotation")]
    [Arguments(true, "displaced")]
    public async Task Should_rotate_only_a_proven_geometric_enclosure(bool moved, string key)
    {
        var material = new BrepRegionId(1);
        var body = AddProbeShell(MakeCavity(moved), new(2, 2, 2), owner: material);
        var regions = body.Regions.ToArray();
        var original = regions[1].Shells.ToArray();
        BrepShellId[] listed = [original[2], original[0], original[1]];
        regions[1] = new(false, listed);
        var radial = Enumerable.Range(0, body.Edges.Length).Select(i => body.GetRadialEdgeUses(new(i)).ToArray()).ToArray();
        var altered = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), body.Faces.ToArray(),
            body.Shells.ToArray(), regions, radial, tolerance: body.Tolerance);
        var ordered = altered.OrderEnclosingShells();
        var ordering = ordered.GetRegion(material).Shells.ToArray().Select(shell => (double)Array.IndexOf(listed, shell)).ToArray();
        await SurfaceControlNetEditTests.CheckValues(ordering, (await CurvatureSampleReference.Read())[$"brep-enclosing-{key}"], 0);
        await Assert.That(ReferenceEquals(altered, ordered)).IsEqualTo(moved);
        await Assert.That(altered.GetRegion(material).Shells.SequenceEqual(listed)).IsTrue();
        await Assert.That(ordered.Regions[0].Shells.SequenceEqual(body.Regions[0].Shells)).IsTrue();
        await Assert.That(ReferenceEquals(ordered, ordered.OrderEnclosingShells())).IsTrue();
        await Assert.That(ordered.Edges.SequenceEqual(altered.Edges)).IsTrue();
        await Assert.That(ordered.GetAuthoredRadialUses(0)).IsNotNull();
    }

    [Test]
    public async Task Should_measure_face_wire_and_point_shell_boxes_and_honor_cancellation()
    {
        var source = MakeCavity(moved: false);
        var outer = source.Regions[1].Shells[0];
        var point = new BrepShellId(source.Shells.Length);
        var wire = new BrepShellId(point.Index + 1);
        source = AddProbeShell(source, new(2, 2, 2), owner: new(1));
        source = AddProbeShell(source, new(2, 3, 4), new(5, 6, 7));
        var edges = source.Edges.ToArray().Select(edge => edge with { Tolerance = .02 }).ToArray();
        var vertices = source.Vertices.ToArray().Select(vertex => vertex with { Tolerance = .01 }).ToArray();
        edges[^1] = edges[^1] with { Tolerance = .001 };
        var body = new Brep(vertices, edges, source.Loops.ToArray(), source.Faces.ToArray(), source.Shells.ToArray(),
            source.Regions.ToArray(), source.Tolerance);
        var native = await CurvatureSampleReference.Read();
        foreach (var (label, shell, mode) in new[] { ("loose", outer, BrepBoundsMode.Loose), ("tight", outer, BrepBoundsMode.Tight),
            ("point", point, BrepBoundsMode.Loose), ("wire", wire, BrepBoundsMode.Loose) })
        {
            var box = body.GetShellBounds(shell, mode);
            await SurfaceControlNetEditTests.CheckValues([box.Min.X, box.Min.Y, box.Min.Z, box.Max.X, box.Max.Y, box.Max.Z],
                native[$"brep-shell-box-{label}"], 1e-11);
        }
        using var cancel = new CancellationTokenSource();
        cancel.Cancel();
        await Assert.That(() => body.OrderEnclosingShells(cancel.Token)).Throws<OperationCanceledException>();
        await Assert.That(() => body.GetShellBounds(outer, cancellationToken: cancel.Token)).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_keep_crossings_of_disjoint_thin_shells_distinct_from_each_others_tolerance_zones()
    {
        // Native topology/shell.rs::thin_shell_face_tol_cap_separates_disjoint_shells_only:
        // the 2e-5 gap exceeds either face's 1e-5 zone but lies within their sum.
        const double gap = 2e-5;
        const double faceTolerance = 1e-5;
        var (body, outer, cavity, voidShell, distant) = ThinCavity(gap, faceTolerance);
        await Assert.That(body.CheckTopology()).IsEmpty();

        await Assert.That(body.ClassifyShellContainment(cavity, outer)).IsEqualTo(BrepShellContainment.DirectlyInside);
        await Assert.That(body.ClassifyShellContainment(cavity, null)).IsEqualTo(BrepShellContainment.Outside);
        await Assert.That(body.ClassifyShellContainment(outer, cavity)).IsEqualTo(BrepShellContainment.Outside);

        var origin = new Point3d(2 * gap, .5, .5);
        var probe = new BrepShellId(body.Shells.Length);
        var withProbe = AddProbeShell(body, origin, owner: new(2));
        await Assert.That(withProbe.ClassifyShellContainment(probe, voidShell)).IsEqualTo(BrepShellContainment.DirectlyInside);
        await Assert.That(withProbe.ClassifyShellContainment(probe, outer)).IsEqualTo(BrepShellContainment.Outside);

        var direction = new Vector3d(1, 0, 0);
        var forward = body.FindFaceHits(origin, direction);
        var reverse = body.FindFaceHits(origin, direction.Scale(-1));
        await Assert.That(forward.Length).IsEqualTo(2);
        await Assert.That(reverse.Length).IsEqualTo(4);
        await Assert.That(forward[0].Point.X).IsEqualTo(1 - gap).Within(1e-10);
        await Assert.That(forward[1].Point.X).IsEqualTo(1).Within(1e-10);
        await Assert.That(reverse[0].Point.X).IsEqualTo(gap).Within(1e-10);
        await Assert.That(reverse[1].Point.X).IsEqualTo(0).Within(1e-10);
        await Assert.That(forward[1].Distance).IsGreaterThan(forward[0].Distance);
        var crossingGap = reverse[1].Distance - reverse[0].Distance;
        await Assert.That(crossingGap).IsEqualTo(gap).Within(1e-14);
        await Assert.That(crossingGap).IsGreaterThan(faceTolerance);
        await Assert.That(crossingGap).IsLessThanOrEqualTo(2 * faceTolerance);
        await Assert.That(body.GetShell(distant).Faces.ToArray().Any(use => use.Face == reverse[2].Face)).IsTrue();
        await Assert.That(body.GetShell(distant).Faces.ToArray().Any(use => use.Face == reverse[3].Face)).IsTrue();
        await Assert.That(body.GetFace(forward[0].Face).Tolerance).IsEqualTo(faceTolerance);
        await Assert.That(body.GetFace(forward[1].Face).Tolerance).IsEqualTo(faceTolerance);
        await Assert.That(body.GetFace(reverse[2].Face).Tolerance).IsEqualTo(1e-3);
    }

    // The native cap test constructs topology and supplies the ray stations directly.
    // Use face identities and shell uses from the boxes so exact threshold comparisons
    // do not depend on the floating-point line/plane intersection at the translated wall.
    [Test]
    public async Task Should_limit_only_the_two_faces_whose_separate_zones_end_before_the_other_wall()
    {
        const double tolerance = 1.4e-7;
        var (body, outer, cavity, _, distant) = ThinCavity(2e-5, 1e-5);
        var reverse = body.FindFaceHits(new(4e-5, .5, .5), new(-1, 0, 0));
        var forward = body.FindFaceHits(new(4e-5, .5, .5), new(1, 0, 0));
        var a = Crossing(body, reverse[0].Face, 0);
        var b = Crossing(body, reverse[1].Face, 2e-5);
        var far = Crossing(body, reverse[2].Face, 10);
        var same = Crossing(body, forward[0].Face, 2e-5);
        var margin = b with { Distance = 2e-5 * (1 + 1e-6) };
        var caps = body.ReadThinShellFaceCaps([a, b, far], tolerance);
        await Assert.That(caps.Count).IsEqualTo(2);
        await Assert.That(caps[a.Face]).IsEqualTo(5e-6);
        await Assert.That(caps[b.Face]).IsEqualTo(5e-6);
        await Assert.That(caps.ContainsKey(far.Face)).IsFalse();
        await Assert.That(body.GetFace(far.Face).Tolerance).IsEqualTo(.001);
        await Assert.That(body.GetShell(distant).Faces.ToArray().Any(use => use.Face == far.Face)).IsTrue();

        foreach (var gap in new[] { 5e-6, 1e-5, 2e-7, 1e-3 })
            await Assert.That(body.ReadThinShellFaceCaps([a, b with { Distance = gap }], tolerance).Count).IsEqualTo(0);
        await Assert.That(body.ReadThinShellFaceCaps([a, margin], tolerance).Count).IsEqualTo(2);
        await Assert.That(body.ReadThinShellFaceCaps([a, margin with { Distance = Math.BitIncrement(margin.Distance) }], tolerance).Count)
            .IsEqualTo(0);
        await Assert.That(body.ReadThinShellFaceCaps([a, same], tolerance).Count).IsEqualTo(0);
        await Assert.That(body.ReadThinShellFaceCaps([a, b], 5e-6).Count).IsEqualTo(0);

        // A later crossing of the same face can reduce its earlier cap.
        var again = a with { Distance = 3.5e-5 };
        var reduced = body.ReadThinShellFaceCaps([a, b, again], tolerance);
        var smaller = (again.Distance - b.Distance) / 4;
        await Assert.That(reduced[a.Face]).IsEqualTo(smaller);
        await Assert.That(reduced[b.Face]).IsEqualTo(smaller);
        await Assert.That(body.GetFace(a.Face).Tolerance).IsEqualTo(1e-5);
        await Assert.That(body.GetFace(b.Face).Tolerance).IsEqualTo(1e-5);
        await Assert.That(body.ClassifyShellContainment(cavity, outer)).IsEqualTo(BrepShellContainment.DirectlyInside);

        static Brep.ShellRayCrossing Crossing(Brep body, BrepFaceId face, double station)
        {
            var owners = Enumerable.Range(0, body.Shells.Length).Where(i =>
                body.GetShell(new(i)).Faces.ToArray().Any(use => use.Face == face)).ToArray();
            return new(station, face, owners[0], owners[1]);
        }
    }

    [Test]
    [Arguments(5e-6, BrepShellContainment.Undetermined)]
    [Arguments(1.5e-5, BrepShellContainment.DirectlyInside)]
    [Arguments(1e-3, BrepShellContainment.DirectlyInside)]
    public async Task Should_resolve_only_walls_separated_beyond_each_individual_zone(double gap,
        BrepShellContainment expected)
    {
        var (body, outer, cavity, _, _) = ThinCavity(gap, 1e-5);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.ClassifyShellContainment(cavity, outer)).IsEqualTo(expected);
    }

    private static (Brep Body, BrepShellId Outer, BrepShellId Cavity, BrepShellId Void, BrepShellId Distant)
        ThinCavity(double gap, double faceTolerance)
    {
        var outerBody = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var cavityBody = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(gap, gap, gap)),
            1 - 2 * gap, 1 - 2 * gap, 1 - 2 * gap);
        // The same ray also crosses an unrelated, more tolerant shell. Its stored zone
        // must not cause the two nearby boundaries to be treated as a single crossing.
        var distantBody = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-11, 0, 0)), 1, 3, 3);
        var gathered = BrepStitcher.Compose([outerBody, cavityBody, distantBody]);
        var faces = gathered.Faces.ToArray();
        for (var i = 0; i < faces.Length; i++)
            faces[i] = faces[i].WithTolerance(i < outerBody.Faces.Length + cavityBody.Faces.Length ? faceTolerance : 1e-3);

        var shells = gathered.Shells.ToArray();
        var regions = gathered.Regions.ToArray();
        var exteriors = regions[0].Shells.ToArray();
        regions[0] = new(true, [exteriors[0], exteriors[2]]);
        var outer = regions[1].Shells[0];
        var cavity = exteriors[1];
        var voidShell = regions[2].Shells[0];
        var distant = regions[3].Shells[0];
        shells[cavity.Index] = new(new(1), shells[cavity.Index].Faces.ToArray());
        regions[1] = new(false, [outer, cavity]);
        regions[2] = new(false, [voidShell], isVoid: true);
        var body = new Brep(gathered.Vertices.ToArray(), gathered.Edges.ToArray(), gathered.Loops.ToArray(), faces,
            shells, regions, gathered.Tolerance);
        return (body, outer, cavity, voidShell, distant);
    }

    private static Brep MakeCavity(bool moved, bool withIsland = false)
    {
        var envelope = BrepPrimitives.CreateBox(Frame3d.Identity, 12, 12, 12);
        var cavity = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(moved ? 14 : 4, 4, 4)), 2, 2, 2);
        var island = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(4.5, 4.5, 4.5)), 1, 1, 1);
        Brep[] pieces = withIsland ? [envelope, cavity, island] : [envelope, cavity];
        var wired = BrepStitcher.StitchAdvanced(pieces.AsSpan(), 0, new(SplitEdgesAtVertices: false)).Body;
        var shells = wired.Shells.ToArray();
        var regions = wired.Regions.ToArray();
        var exteriors = regions[0].Shells.ToArray();
        regions[0] = new(true, [exteriors[0]]);
        var exteriorCavity = exteriors[1];
        shells[exteriorCavity.Index] = new(new(1), shells[exteriorCavity.Index].Faces.ToArray());
        regions[1] = new(false, [regions[1].Shells[0], exteriorCavity]);
        if (withIsland)
        {
            var exteriorIsland = exteriors[2];
            shells[exteriorIsland.Index] = new(new(2), shells[exteriorIsland.Index].Faces.ToArray());
            regions[2] = new(false, [regions[2].Shells[0], exteriorIsland], isVoid: true);
        }
        else
            regions[2] = new(false, regions[2].Shells.ToArray(), isVoid: true);
        return new(wired.Vertices.ToArray(), wired.Edges.ToArray(), wired.Loops.ToArray(), wired.Faces.ToArray(),
            shells, regions, wired.Tolerance);
    }

    private static Brep AddProbeShell(Brep body, Point3d start, Point3d? end = null, BrepRegionId owner = default)
    {
        var vertex = new BrepVertexId(body.Vertices.Length);
        var edge = new BrepEdgeId(body.Edges.Length);
        BrepVertex[] vertices = end is { } finish ? [.. body.Vertices, new(start), new(finish)] : [.. body.Vertices, new(start)];
        BrepEdge[] edges = end is { } stop
            ? [.. body.Edges, new(new LineSegment3d(start, stop), new(0, 1), vertex, new(vertex.Index + 1))]
            : body.Edges.ToArray();
        var regions = body.Regions.ToArray();
        var shell = new BrepShellId(body.Shells.Length);
        var region = regions[owner.Index];
        regions[owner.Index] = new(region.IsExterior, [.. region.Shells, shell], region.IsVoid);
        BrepShell added = end.HasValue ? new(owner, [], [edge]) : new(owner, [], null, vertex);
        return new(vertices, edges, body.Loops.ToArray(), body.Faces.ToArray(), [.. body.Shells, added], regions, body.Tolerance);
    }
}
