using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepCrossedFaceSeamTests
{
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_split_the_native_cylinder_patch_with_one_shared_edge(bool swap, bool lifted)
    {
        var reference = await CurvatureSampleReference.Read();
        var native = reference["periodic-face-seams-crossed-cylinder"];
        var axis = swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var crossed = CylinderPatch(swap, lifted: lifted);
        var source = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(crossed));

        var split = source.TrySplitFaceAtPeriodicSeam(Face, axis, out var cut, out var added);

        await Assert.That(split).IsTrue();
        await Assert.That(added).IsEqualTo(new BrepFaceId(1));
        await Assert.That(cut.Faces.Length - source.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(cut.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(cut.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(cut.Edges.Length).IsEqualTo((int)native[3]);
        var incidence = Enumerable.Range(0, cut.Edges.Length).Select(i => cut.GetRadialEdgeUses(new(i)).Length).Order().ToArray();
        await Assert.That(incidence.SequenceEqual(native.Skip(4).Select(count => (int)count))).IsTrue();
        var seam = new BrepEdgeId(cut.Edges.Length - 1);
        var seamUses = cut.GetRadialEdgeUses(seam).ToArray();
        await Assert.That(seamUses[0].IsUpper).IsNotEqualTo(seamUses[1].IsUpper);
        await Assert.That(cut.GetEdgeLength(seam)).IsEqualTo(2).Within(1e-10);

        var record = BrepConverter.ToRecordWithRadialUses(cut);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var sides = reference["periodic-edge-sides-crossed-cylinder"];
        for (var i = 0; i < restored.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            await Assert.That(restored.GetFaceEdgeIds(id).Length).IsEqualTo(4);
            await Assert.That(restored.IsFaceOnBothSidesOfEdge(id, seam)).IsEqualTo(sides[i] != 0);
            await Assert.That(restored.TrySplitFaceAtPeriodicSeam(id, axis, out var same, out _)).IsFalse();
            await Assert.That(ReferenceEquals(same, restored)).IsTrue();
            await Assert.That(restored.TryGetFaceSeamContacts(id, axis, out var contacts)).IsTrue();
            await Assert.That(contacts.Length).IsEqualTo(0);
        }
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    public async Task Should_find_native_contacts_on_spatial_edges_without_uv_jumps(bool swap, bool analytic)
    {
        var native = (await CurvatureSampleReference.Read())["periodic-face-seams-spatial-stations"];
        var source = CylinderPatch(swap, lifted: true, analytic: analytic);
        var axis = swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;

        var found = source.TryGetFaceSeamContacts(Face, axis, out var contacts);

        await Assert.That(found).IsTrue();
        await Assert.That(contacts.Length * 3).IsEqualTo(native.Length);
        for (var i = 0; i < contacts.Length; i++)
        {
            var hit = contacts[i];
            await Assert.That(hit.Edge).IsEqualTo(new BrepEdgeId(2 * i));
            await Assert.That(hit.EdgeParameter).IsEqualTo(analytic ? 0 : 1).Within(1e-9);
            await Assert.That(hit.Point.X).IsEqualTo(native[3 * i]).Within(1e-9);
            await Assert.That(hit.Point.Y).IsEqualTo(native[3 * i + 1]).Within(1e-9);
            await Assert.That(hit.Point.Z).IsEqualTo(native[3 * i + 2]).Within(1e-9);
        }
    }

    [Test]
    [Arguments("positive", false, false)]
    [Arguments("negative", false, false)]
    [Arguments("positive", true, false)]
    [Arguments("negative", true, false)]
    [Arguments("positive", false, true)]
    [Arguments("negative", true, true)]
    public async Task Should_keep_a_hole_on_its_side_of_the_cut(string hole, bool swap, bool lifted)
    {
        var native = (await CurvatureSampleReference.Read())[$"periodic-face-seams-hole-{hole}"];
        var source = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(CylinderPatch(swap, hole, lifted)));
        var axis = swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;

        var split = source.TrySplitFaceAtPeriodicSeam(Face, axis, out var cut, out var added);

        await Assert.That(split).IsTrue();
        await Assert.That(added.HasValue).IsTrue();
        await Assert.That(cut.Faces.Length - source.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(cut.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(cut.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(cut.Edges.Length).IsEqualTo((int)native[3]);
        var record = BrepConverter.ToRecordWithRadialUses(cut);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var loopCounts = restored.Faces.ToArray().Select(face => face.Loops.Length).Order().ToArray();
        await Assert.That(loopCounts.SequenceEqual(native.Skip(4).Take(2).Select(n => (int)n))).IsTrue();
        var faceId = new BrepFaceId(Array.FindIndex(restored.Faces.ToArray(), face => face.Loops.Length == 2));
        await Assert.That(restored.GetFaceLoopUvOrientation(faceId, new(1))).IsEqualTo(BrepLoopOrientation.Clockwise);
        for (var i = 4; i < 8; i++)
        {
            var uses = restored.GetRadialEdgeUses(new(i)).ToArray();
            await Assert.That(uses.Length).IsEqualTo(1);
            await Assert.That(uses[0].Face).IsEqualTo(faceId);
            await Assert.That(uses[0].LoopIndex).IsEqualTo(1);
        }
        var incidence = Enumerable.Range(0, restored.Edges.Length).Select(i => restored.GetRadialEdgeUses(new(i)).Length).Order();
        await Assert.That(incidence.SequenceEqual(native.Skip(6).Select(n => (int)n))).IsTrue();
    }

    [Test]
    [Arguments("crossing", false, false)]
    [Arguments("crossing", true, true)]
    [Arguments("two-crossing", true, false)]
    [Arguments("two-crossing", false, true)]
    [Arguments("mixed", false, true)]
    public async Task Should_split_only_the_material_intervals_between_crossed_holes(string fixture, bool swap, bool lifted)
    {
        var reference = await CurvatureSampleReference.Read();
        var native = reference[$"periodic-face-seams-hole-{fixture}"];
        var seamHeights = reference[$"periodic-face-seams-spans-{fixture}"];
        var source = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(CylinderPatch(swap, fixture, lifted)));
        var axis = swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;

        var split = source.TrySplitFaceAtPeriodicSeam(Face, axis, out var cut, out var added);

        await Assert.That(split).IsTrue();
        await Assert.That(added.HasValue).IsTrue();
        await Assert.That(cut.Faces.Length - source.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(cut.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(cut.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(cut.Edges.Length).IsEqualTo((int)native[3]);
        await Assert.That(cut.Loops.Length).IsEqualTo((int)(native[4] + native[5]));
        var record = BrepConverter.ToRecordWithRadialUses(cut);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var incidence = Enumerable.Range(0, restored.Edges.Length).Select(i => restored.GetRadialEdgeUses(new(i)).Length).Order();
        await Assert.That(incidence.SequenceEqual(native.Skip(6).Select(n => (int)n))).IsTrue();
        var seams = Enumerable.Range(0, restored.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => restored.GetRadialEdgeUses(id).Length == 2)
            .Select(id => (Edge: restored.GetEdge(id), Uses: restored.GetRadialEdgeUses(id).ToArray()))
            .OrderBy(seam => restored.GetVertex(seam.Edge.StartVertex!.Value).Point.Z).ToArray();
        await Assert.That(seams.Length * 2).IsEqualTo(seamHeights.Length);
        for (var i = 0; i < seams.Length; i++)
        {
            var (edge, uses) = seams[i];
            await Assert.That(restored.GetVertex(edge.StartVertex!.Value).Point.Z).IsEqualTo(seamHeights[2 * i]).Within(1e-9);
            await Assert.That(restored.GetVertex(edge.EndVertex!.Value).Point.Z).IsEqualTo(seamHeights[2 * i + 1]).Within(1e-9);
            await Assert.That(uses[0].Face).IsNotEqualTo(uses[1].Face);
            await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
        }
        var area = fixture == "mixed" ? 1.5 * Math.PI - Math.PI / 9 : 1.5 * Math.PI;
        await Assert.That(restored.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(area).Within(1e-7);
    }

    [Test]
    [Arguments("touching", false, false)]
    [Arguments("touching-negative", false, false)]
    [Arguments("touching", true, true)]
    [Arguments("touching-negative", true, true)]
    public async Task Should_reuse_the_collinear_hole_edge_and_split_only_material(string fixture, bool swap, bool lifted)
    {
        var source = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(CylinderPatch(swap, fixture, lifted)));
        var axis = swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var retainedEdge = new BrepEdgeId(fixture == "touching" ? 7 : 5);

        var split = source.TrySplitFaceAtPeriodicSeam(Face, axis, out var body, out var added);

        await Assert.That(split).IsTrue();
        await Assert.That(added.HasValue).IsTrue();
        await Assert.That(body.GetEdge(retainedEdge)).IsEqualTo(source.GetEdge(retainedEdge));
        var reference = await CurvatureSampleReference.Read();
        var native = reference["periodic-face-seams-retry-touching-negative"];
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[4]);

        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.GetRadialEdgeUses(retainedEdge).Length).IsEqualTo(1);
        await Assert.That(restored.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(5 * Math.PI / 3).Within(1e-7);
        var shared = Enumerable.Range(0, restored.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => restored.GetRadialEdgeUses(id).Length == 2).Select(restored.GetEdge)
            .OrderBy(edge => restored.GetVertex(edge.StartVertex!.Value).Point.Z).ToArray();
        var endpoints = reference["periodic-face-seams-retry-spans-touching-negative"];
        await Assert.That(shared.Length * 2).IsEqualTo(endpoints.Length);
        for (var i = 0; i < shared.Length; i++)
        {
            await Assert.That(restored.GetVertex(shared[i].StartVertex!.Value).Point.Z).IsEqualTo(endpoints[2 * i]).Within(1e-9);
            await Assert.That(restored.GetVertex(shared[i].EndVertex!.Value).Point.Z).IsEqualTo(endpoints[2 * i + 1]).Within(1e-9);
        }
    }

    [Test]
    public async Task Should_keep_the_source_when_the_seam_trim_does_not_lift_to_its_edge()
    {
        var fixture = CylinderPatch(swap: false, "touching");
        var edges = fixture.Edges.ToArray();
        var edge = edges[7];
        var start = fixture.GetVertex(edge.StartVertex!.Value).Point;
        var end = fixture.GetVertex(edge.EndVertex!.Value).Point;
        var middle = start.Midpoint(end).Along(new(.05, 0, 0), 1);
        edges[7] = edge with { Curve = new BSplineCurve(2, [start, middle, end], [0, 0, 0, 1, 1, 1]) };
        var source = new Brep(fixture.Vertices.ToArray(), edges, fixture.Loops.ToArray(), fixture.Faces.ToArray(),
            fixture.Shells.ToArray(), fixture.Regions.ToArray());

        var split = source.TrySplitFaceAtPeriodicSeam(Face, SurfaceParameterAxis.U, out var body, out var added);

        await Assert.That(split).IsFalse();
        await Assert.That(ReferenceEquals(body, source)).IsTrue();
        await Assert.That(added.HasValue).IsFalse();
    }

    [Test]
    public async Task Should_distinguish_a_torus_self_seam_from_an_open_boundary()
    {
        var native = (await CurvatureSampleReference.Read())["periodic-edge-sides-torus"];
        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, 5, 1);
        for (var i = 0; i < torus.Edges.Length; i++)
            await Assert.That(torus.IsFaceOnBothSidesOfEdge(Face, new(i))).IsEqualTo(native[i] != 0);

        var cylinder = CylinderPatch(swap: false);
        await Assert.That(cylinder.IsFaceOnBothSidesOfEdge(Face, new(0))).IsFalse();
        await Assert.That(cylinder.TrySplitFaceAtPeriodicSeam(Face, SurfaceParameterAxis.V, out var unchanged, out var added)).IsFalse();
        await Assert.That(ReferenceEquals(cylinder, unchanged)).IsTrue();
        await Assert.That(added.HasValue).IsFalse();
    }

    [Test]
    [Arguments(false, false, false)]
    [Arguments(true, false, false)]
    [Arguments(false, true, false)]
    [Arguments(true, true, false)]
    [Arguments(false, true, true)]
    [Arguments(true, true, true)]
    public async Task Should_partition_a_concave_cylinder_into_three_native_patches(bool swap, bool atVertices, bool liftedVertices)
    {
        var reference = await CurvatureSampleReference.Read();
        var suffix = atVertices ? "-vertices" : "";
        var native = reference[$"periodic-face-seams-concave-cylinder{suffix}"];
        var intervals = reference[$"periodic-face-seams-concave-spans{suffix}"];
        var axis = swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var source = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(ConcaveCylinder(swap, atVertices, liftedVertices)));

        var split = source.TryPartitionFaceAtPeriodicSeam(Face, axis, out var cut, out var added);

        await Assert.That(split).IsTrue();
        await Assert.That(added.Length).IsEqualTo((int)native[0]);
        await Assert.That(cut.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(cut.Vertices.Length).IsEqualTo((int)native[2]);
        if (atVertices)
            await Assert.That(cut.Vertices.Length).IsEqualTo(source.Vertices.Length);
        await Assert.That(cut.Edges.Length).IsEqualTo((int)native[3]);
        var record = BrepConverter.ToRecordWithRadialUses(cut);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var counts = Enumerable.Range(0, restored.Faces.Length).Select(i => restored.GetFaceEdgeIds(new(i)).Length).Order();
        await Assert.That(counts.SequenceEqual(native.Skip(4).Select(n => (int)n))).IsTrue();
        var seams = Enumerable.Range(0, restored.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => restored.GetRadialEdgeUses(id).Length == 2).Select(restored.GetEdge)
            .OrderBy(edge => restored.GetVertex(edge.StartVertex!.Value).Point.Z).ToArray();
        await Assert.That(seams.Length * 2).IsEqualTo(intervals.Length);
        for (var i = 0; i < seams.Length; i++)
        {
            await Assert.That(restored.GetVertex(seams[i].StartVertex!.Value).Point.Z).IsEqualTo(intervals[2 * i]).Within(1e-9);
            await Assert.That(restored.GetVertex(seams[i].EndVertex!.Value).Point.Z).IsEqualTo(intervals[2 * i + 1]).Within(1e-9);
        }
        await Assert.That(restored.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(4 * Math.PI / 3).Within(1e-7);
        await Assert.That(source.TrySplitFaceAtPeriodicSeam(Face, axis, out var unchanged, out _)).IsFalse();
        await Assert.That(ReferenceEquals(unchanged, source)).IsTrue();
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(true, true)]
    public async Task Should_end_the_new_seam_at_the_collinear_outer_boundary(bool swap, bool atVertices)
    {
        var source = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(ConcaveCylinder(swap, atVertices,
            liftedVertices: false, shelf: true)));
        var axis = swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var retainedEdge = new BrepEdgeId(atVertices ? 4 : 3);

        var split = source.TrySplitFaceAtPeriodicSeam(Face, axis, out var cut, out var added);

        await Assert.That(split).IsTrue();
        await Assert.That(added.HasValue).IsTrue();
        var reference = await CurvatureSampleReference.Read();
        var native = reference["periodic-face-seams-retry-shelf"];
        await Assert.That(cut.Faces.Length).IsEqualTo((int)native[2]);
        await Assert.That(cut.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(cut.Edges.Length).IsEqualTo((int)native[4]);
        await Assert.That(cut.GetEdge(retainedEdge)).IsEqualTo(source.GetEdge(retainedEdge));
        var record = BrepConverter.ToRecordWithRadialUses(cut);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.GetRadialEdgeUses(retainedEdge).Length).IsEqualTo(1);
        var shared = Enumerable.Range(0, restored.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => restored.GetRadialEdgeUses(id).Length == 2).Select(restored.GetEdge).ToArray();
        await Assert.That(shared.Length).IsEqualTo(1);
        var endpoints = reference["periodic-face-seams-retry-spans-shelf"];
        await Assert.That(restored.GetVertex(shared[0].StartVertex!.Value).Point.Z).IsEqualTo(endpoints[0]).Within(1e-9);
        await Assert.That(restored.GetVertex(shared[0].EndVertex!.Value).Point.Z).IsEqualTo(endpoints[1]).Within(1e-9);
        await Assert.That(restored.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(1.5 * Math.PI).Within(1e-7);
    }

    internal static Brep ConcaveCylinder(bool swap, bool atVertices, bool liftedVertices, bool shelf = false)
    {
        var cylinder = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 2, 4).ToBSplineSurface();
        var u = cylinder.ActiveSurfaceBounds.U;
        var v = cylinder.ActiveSurfaceBounds.V;
        var left = u.Evaluate(.875);
        var right = u.Evaluate(.125) + u.Length;
        var notch = QuarterArcParameter(u, 15) + u.Length;
        var a = v.Evaluate(.25);
        var b = v.Evaluate(.75);
        var c = v.Evaluate(.625);
        var d = v.Evaluate(.375);
        Point2d[] corners = shelf
            ? [new(left, a), new(right, a), new(right, b), new(u.Max, b), new(u.Max, v.Midpoint), new(left, v.Midpoint)]
            : [new(left, a), new(right, a), new(right, b), new(left, b), new(left, c), new(notch, c), new(notch, d), new(left, d)];
        var polygon = new List<Point2d>();
        for (var i = 0; i < corners.Length; i++)
        {
            var start = corners[i];
            var end = corners[(i + 1) % corners.Length];
            polygon.Add(start);
            if (atVertices && start.Y == end.Y && Math.Min(start.X, end.X) < u.Max && u.Max < Math.Max(start.X, end.X))
                polygon.Add(new(u.Max, start.Y));
        }
        var outline = polygon.ToArray();
        var vertices = Array.ConvertAll(outline, uv => new BrepVertex(cylinder.Evaluate(Wrap(uv.X), uv.Y)));
        var edges = new BrepEdge[outline.Length];
        var trims = new BrepEdgeUse[edges.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            var next = (i + 1) % outline.Length;
            var start = outline[i];
            var end = outline[next];
            var horizontal = start.Y == end.Y;
            var from = horizontal ? start.X : start.Y;
            var to = horizontal ? end.X : end.Y;
            var range = new ParameterInterval(from, to);
            var reversed = from > to;
            var low = reversed ? end : start;
            var high = reversed ? start : end;
            var spatial = horizontal ? Across(cylinder.CreateIsoCurveAtV(start.Y), range) : cylinder.CreateIsoCurveAtU(Wrap(start.X));
            edges[i] = new(spatial, range, new(reversed ? next : i), new(reversed ? i : next));
            var shift = atVertices && !liftedVertices && double.Lerp(low.X, high.X, .5) > u.Max ? u.Length : 0;
            trims[i] = new(new(i), reversed != swap, new BSplineCurve(1, [Map(low, shift), Map(high, shift)],
                [range.Min, range.Min, range.Max, range.Max]));
        }
        if (swap)
            Array.Reverse(trims);
        return new(vertices, edges, [new(trims)], [new(swap ? cylinder.SwapUV() : cylinder, [new(0)])],
            [new(new(0), [new(Face, false), new(Face, true)])], [new(true, [new(0)])]);

        double Wrap(double parameter) => parameter > u.Max ? parameter - u.Length : parameter;
        Point3d Map(Point2d point, double shift) => swap ? new(point.Y, point.X - shift, 0) : new(point.X - shift, point.Y, 0);
        BSplineCurve Across(BSplineCurve curve, ParameterInterval range)
        {
            if (range.Max <= u.Max)
                return curve.Extract(range);
            if (range.Min >= u.Max)
                return curve.Extract(range.Translate(-u.Length)).Reparameterize(range);
            var first = curve.Extract(new(range.Min, u.Max));
            var second = curve.Extract(new(u.Min, Wrap(range.Max))).Reparameterize(new(u.Max, range.Max));
            return BSplineCurve.FromControlNet(first.Degree, [.. first.ControlPoints, .. second.ControlPoints],
                [.. first.Knots, .. second.Knots[(second.Degree + 1)..]], [.. first.Weights, .. second.Weights]);
        }
    }

    internal static Brep CylinderPatch(bool swap, string? hole = null, bool lifted = false, bool analytic = false)
    {
        var cylinder = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 2, 4).ToBSplineSurface();
        var surface = swap ? cylinder.SwapUV() : cylinder;
        var u = cylinder.ActiveSurfaceBounds.U;
        var v = cylinder.ActiveSurfaceBounds.V;
        var u0 = u.Evaluate(.875);
        var u1 = u.Evaluate(.125);
        var v0 = v.Evaluate(.25);
        var v1 = v.Evaluate(.75);
        List<BrepVertex> vertices = [new(cylinder.Evaluate(u0, v0)), new(cylinder.Evaluate(u1, v0)),
            new(cylinder.Evaluate(u1, v1)), new(cylinder.Evaluate(u0, v1))];
        List<BrepEdge> edges =
        [
            new(OuterArc(v0), OuterRange(), new(0), new(1)),
            new(new LineSegment3d(vertices[1].Point, vertices[2].Point), new(0, 1), new(1), new(2)),
            new(OuterArc(v1), OuterRange(), new(3), new(2)),
            new(new LineSegment3d(vertices[0].Point, vertices[3].Point), new(0, 1), new(0), new(3))
        ];
        BrepEdgeUse[] uses =
        [
            new(new(0), false, Lift(v0, u0, u1)),
            new(new(1), false, new LineSegment3d(Uv(lifted ? u1 + u.Length : u1, v0), Uv(lifted ? u1 + u.Length : u1, v1))),
            new(new(2), true, Lift(v1, u0, u1)),
            new(new(3), true, new LineSegment3d(Uv(u0, v0), Uv(u0, v1)))
        ];
        OrientForSwap(uses);
        var loops = new List<BrepLoop> { new(uses) };
        switch (hole)
        {
            case "positive":
                AddHole(15, 30, 1.5, 2.5);
                break;
            case "negative":
                AddHole(330, 345, 1.5, 2.5);
                break;
            case "crossing":
                AddHole(330, 15, 1.5, 2.5);
                break;
            case "two-crossing":
            case "mixed":
                AddHole(330, 15, 1.25, 1.75);
                AddHole(330, 15, 2.25, 2.75);
                if (hole == "mixed")
                    AddHole(25, 35, 1.5, 2.5);
                break;
            case "touching":
                AddHole(0, 30, 1.5, 2.5);
                break;
            case "touching-negative":
                AddHole(330, 360, 1.5, 2.5);
                break;
        }
        var ids = Enumerable.Range(0, loops.Count).Select(index => new BrepLoopId(index)).ToArray();
        return new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), [new(surface, ids)],
            [new(new(0), [new(Face, false), new(Face, true)])], [new(true, [new(0)])]);

        void AddHole(double from, double to, double low, double high)
        {
            var a = Angle(from);
            var b = Angle(to);
            var c = v.Evaluate(low / 4);
            var d = v.Evaluate(high / 4);
            var vertex = vertices.Count;
            var edge = edges.Count;
            vertices.AddRange([new(cylinder.Evaluate(a, c)), new(cylinder.Evaluate(b, c)),
                new(cylinder.Evaluate(b, d)), new(cylinder.Evaluate(a, d))]);
            var crossing = from > to;
            var shift = lifted && from < 90 ? u.Length : 0;
            var endShift = crossing && lifted ? u.Length : shift;
            edges.AddRange([
                new(crossing ? Arc(c, a, b) : cylinder.CreateIsoCurveAtV(c).Extract(new(a, b)),
                    crossing ? new(0, 2) : new(a, b), new(vertex), new(vertex + 1)),
                new(new LineSegment3d(vertices[vertex + 1].Point, vertices[vertex + 2].Point), new(0, 1), new(vertex + 1), new(vertex + 2)),
                new(crossing ? Arc(d, a, b) : cylinder.CreateIsoCurveAtV(d).Extract(new(a, b)),
                    crossing ? new(0, 2) : new(a, b), new(vertex + 3), new(vertex + 2)),
                new(new LineSegment3d(vertices[vertex].Point, vertices[vertex + 3].Point), new(0, 1), new(vertex), new(vertex + 3)),
            ]);
            BrepEdgeUse[] inner =
            [
                new(new(edge), true, crossing ? Lift(c, a, b) : Segment(Uv(a + shift, c), Uv(b + endShift, c), a, b)),
                new(new(edge + 3), false, new LineSegment3d(Uv(a + shift, c), Uv(a + shift, d))),
                new(new(edge + 2), false, crossing ? Lift(d, a, b) : Segment(Uv(a + shift, d), Uv(b + endShift, d), a, b)),
                new(new(edge + 1), true, new LineSegment3d(Uv(b + endShift, c), Uv(b + endShift, d))),
            ];
            OrientForSwap(inner);
            loops.Add(new(inner));
        }

        Point3d Uv(double a, double b) => swap ? new(b, a, 0) : new(a, b, 0);
        BSplineCurve Lift(double h, double first, double last) => lifted
            ? new(1, [Uv(first, h), Uv(u.Max, h), Uv(last + u.Length, h)], [0, 0, 1, 2, 2])
            : BSplineCurve.FromControlNet(1, [Uv(first, h), Uv(u.Max, h), Uv(u.Min, h), Uv(last, h)], [0, 0, 1, 1, 2, 2]);
        static BSplineCurve Segment(Point3d a, Point3d b, double from, double to) =>
            new(1, [a, b], [from, from, to, to]);
        ParameterInterval OuterRange() => analytic ? new(-Math.PI / 4, Math.PI / 4) : new(0, 2);
        ICurve3d OuterArc(double h) => analytic
            ? new CircularArc3d(new Circle3d(Frame3d.Identity.Translate(new(0, 0, cylinder.Evaluate(u.Min, h).Z)), 2),
                -Math.PI / 4, Math.PI / 4)
            : Arc(h);
        BSplineCurve Arc(double h, double? from = null, double? to = null)
        {
            var circle = cylinder.CreateIsoCurveAtV(h);
            var first = circle.Extract(new(from ?? u0, u.Max)).Reparameterize(new(0, 1));
            var second = circle.Extract(new(u.Min, to ?? u1)).Reparameterize(new(1, 2));
            return BSplineCurve.FromControlNet(first.Degree, [.. first.ControlPoints, .. second.ControlPoints],
                [.. first.Knots, .. second.Knots[(second.Degree + 1)..]], [.. first.Weights, .. second.Weights]);
        }

        double Angle(double degrees) => QuarterArcParameter(u, degrees);

        void OrientForSwap(BrepEdgeUse[] trims)
        {
            if (!swap)
                return;
            Array.Reverse(trims);
            for (var i = 0; i < trims.Length; i++)
                trims[i] = trims[i] with { IsReversed = !trims[i].IsReversed };
        }
    }

    internal static double QuarterArcParameter(ParameterInterval chart, double degrees)
    {
        var quarter = Math.Floor(degrees / 90);
        var halfAngle = (degrees - 90 * quarter) * Math.PI / 360;
        var start = Math.Sin(halfAngle);
        var end = Math.Sin(Math.PI / 4 - halfAngle);
        return chart.Evaluate((quarter + start / (start + end)) / 4);
    }
}
