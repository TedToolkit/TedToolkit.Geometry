using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepFacetedReaderTests
{
    [Test]
    [Arguments(51, "explicit")]
    [Arguments(66, "implicit")]
    public async Task Should_share_polygon_edges_in_a_faceted_solid(int id, string key)
    {
        var record = Reader().ReadSolid((ulong)id);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Assert.That(body.ClassifyPoint(new(1, 1, 1), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(new(8, 8, 8), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        await Assert.That(record.Faces.All(face => face.Plane is not null)).IsTrue();
        for (var i = 0; i < record.Edges.Length; i++)
        {
            var edge = record.Edges[i];
            await Assert.That(edge.Curve).IsTypeOf<SegmentRecord>();
            await Assert.That((edge.Start, edge.End)).IsEqualTo((0d, 1d));
            await Assert.That(record.Loops.SelectMany(loop => loop.Trims).Count(trim => trim.Edge == i)).IsEqualTo(2);
        }
        await CompareGeometry(record, key, "tetrahedron", 50 * (3 + Math.Sqrt(3)), 1_000d / 6);
    }

    [Test]
    public async Task Should_infer_the_outer_polygon_when_the_hole_appears_first()
    {
        var record = Reader().ReadPlanarFace(89);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        var outer = record.Loops[face.Loops[0]].Trims.First();
        var edge = record.Edges[outer.Edge!.Value];
        var vertex = outer.IsReversed ? edge.EndVertex : edge.StartVertex;
        await Assert.That(record.Vertices[vertex!.Value].Point).IsEqualTo(new Coordinate3(0, 0, 0));
        await Assert.That(face.Loops.Length).IsEqualTo(2);
        await CompareGeometry(record, "hole", "hole", 84, 0);
    }

    [Test]
    [Arguments(133, 134, "slits-explicit")]
    [Arguments(135, 136, "slits-inferred")]
    public async Task Should_remove_independent_inner_slits_from_a_plate_with_a_hole(int faceId, int shellId, string key)
    {
        var reader = Reader();
        foreach (var record in new[] { reader.ReadPlanarFace((ulong)faceId), reader.ReadShell((ulong)shellId) })
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That(record.Loops.Length).IsEqualTo(2);
            await CompareGeometry(record, key, "hole", 84, 0);
        }
    }

    [Test]
    public async Task Should_keep_a_vertex_bound_at_the_end_of_a_removed_slit()
    {
        var record = Reader().ReadShell(140);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Loops.Length).IsEqualTo(3);
        var vertex = record.Loops[record.Faces.Single().Loops[^1]].Vertex;
        await Assert.That(record.Vertices[vertex!.Value].Point).IsEqualTo(new Coordinate3(2, 2, 0));
        await CompareGeometry(record, "slits-vertex", "hole", 84, 0, standaloneMeshVertices: 1);
    }

    [Test]
    public async Task Should_remove_independent_inner_slits_from_a_spline_sheet()
    {
        var reader = Reader();
        foreach (var record in new[] { reader.ReadSplineFace(159), reader.ReadSplineShell(160), reader.ReadShell(160) })
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That(record.Loops.Length).IsEqualTo(2);
            await CompareGeometry(record, "slits-spline", "hole", 84, 0);
        }
    }

    [Test]
    public async Task Should_preserve_the_entire_slit_when_its_edge_is_shared_with_another_face()
    {
        var record = Reader().ReadShell(154);
        var plate = record.Faces[0];
        await Assert.That(plate.Loops.Length).IsEqualTo(3);
        var slit = record.Loops[plate.Loops[1]].Trims;
        await Assert.That(slit.Length).IsEqualTo(4);
        var incidence = slit.Select(trim => trim.Edge!.Value).Distinct()
            .Select(edge => record.Loops.SelectMany(loop => loop.Trims).Count(trim => trim.Edge == edge))
            .Order().ToArray();
        await Assert.That(incidence).IsEquivalentTo(new[] { 2, 3 });
        await Assert.That((await ReadRust())["errors"][3]).IsEqualTo(1d);
    }

    [Test]
    public async Task Should_keep_an_explicit_outer_slit_and_reject_a_slit_without_a_planar_area()
    {
        var reader = Reader();
        var outer = reader.ReadPlanarFace(156);
        await Assert.That(outer.Loops.Length).IsEqualTo(2);
        await Assert.That(outer.Loops[outer.Faces.Single().Loops[0]].Trims.Select(trim => trim.Edge).Distinct().Count())
            .IsEqualTo(2);
        Action readSoleSlit = () => reader.ReadPlanarFace(157);
        await Assert.That(readSoleSlit).Throws<StepGeometryException>();
        var errors = (await ReadRust())["errors"];
        await Assert.That(errors[4]).IsEqualTo(1d);
        await Assert.That(errors[5]).IsEqualTo(1d);
    }

    [Test]
    public async Task Should_preserve_a_boundary_that_retraces_three_independent_arms()
    {
        var record = Reader().ReadPlanarFace(164);
        var loop = record.Loops[record.Faces.Single().Loops[1]];
        await Assert.That(loop.Trims.Length).IsEqualTo(6);
        await Assert.That(loop.Trims.GroupBy(trim => trim.Edge).Count()).IsEqualTo(3);
        await Assert.That((await ReadRust())["errors"][6]).IsEqualTo(1d);
    }

    [Test]
    [Arguments(166, 173, "same-sense-hole", false)]
    [Arguments(168, 174, "marked-hole", false)]
    [Arguments(170, 175, "clockwise-outer", true)]
    [Arguments(171, 172, "spline-hole-sense", false)]
    public async Task Should_select_the_outer_loop_and_repair_both_directions(int faceId, int shellId, string key, bool reversed)
    {
        var reader = Reader();
        var direct = faceId == 171 ? reader.ReadSplineFace((ulong)faceId) : reader.ReadPlanarFace((ulong)faceId);
        var reference = (await ReadRust())[$"{key}-loops"];
        await Assert.That(reference[0] != 0).IsEqualTo(reversed);
        await Assert.That(reference[1]).IsGreaterThan(0);
        await Assert.That(reference[2]).IsLessThan(0);
        await Assert.That(-reference[2] / reference[1]).IsEqualTo(.16).Within(1e-12);
        foreach (var record in new[] { direct, reader.ReadShell((ulong)shellId) })
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var face = record.Faces.Single();
            await Assert.That(face.FirstSideIsReversed).IsEqualTo(reversed);
            await Assert.That(record.Shells.Single().Faces.Single().IsReversed).IsEqualTo(reversed);
            await Assert.That(face.Loops.Length).IsEqualTo(2);
            var exterior = PolygonArea(record.Loops[face.Loops[0]]);
            var interior = PolygonArea(record.Loops[face.Loops[1]]);
            await Assert.That(exterior).IsGreaterThan(0);
            await Assert.That(interior).IsLessThan(0);
            await Assert.That(-interior / exterior).IsEqualTo(.16).Within(1e-12);
            await CompareGeometry(record, key, "hole", 84, 0);
        }

        static double PolygonArea(LoopRecord loop)
        {
            var points = loop.Trims.Select(trim =>
            {
                var curve = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
                return curve.Evaluate(trim.IsReversed ? curve.DomainEnd : curve.DomainStart);
            }).ToArray();
            return points.Select((a, i) =>
            {
                var b = points[(i + 1) % points.Length];
                return a.X * b.Y - b.X * a.Y;
            }).Sum() * .5;
        }
    }

    [Test]
    public async Task Should_walk_a_tangent_bore_in_the_outer_loop_and_keep_the_solid_closed()
    {
        var reader = Reader();
        var record = reader.ReadSolid(364);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var kernel = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(kernel.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(kernel))).IsEqualTo(json);

        var contacts = (await ReadRust())["tangent-bore-contacts"];
        await Assert.That(contacts.SequenceEqual(new[] { 1d, 0d, 6d })).IsTrue();
        await Assert.That(record.Faces.Count(face => face.Loops.Length == 2)).IsEqualTo(1);
        foreach (var shape in new[] { record, reader.ReadPlanarFace(298) })
        {
            var face = shape.Faces[0];
            var trims = shape.Loops[face.Loops.Single()].Trims;
            await Assert.That(trims.Length).IsEqualTo(6);
            var touch = Array.FindIndex(shape.Vertices.ToArray(), vertex => vertex.Point == new Coordinate3(10, 5, 5));
            var starts = trims.Select(trim =>
            {
                var edge = shape.Edges[trim.Edge!.Value];
                return trim.IsReversed ? edge.EndVertex : edge.StartVertex;
            }).ToArray();
            await Assert.That(starts.Count(vertex => vertex == touch)).IsEqualTo(2);
            var rim = Array.FindIndex(trims.ToArray(), trim => shape.Edges[trim.Edge!.Value].CurveLabel is CircleRecord);
            await Assert.That(starts[rim]).IsEqualTo(touch);
            await Assert.That(starts[(rim + 1) % trims.Length]).IsEqualTo(touch);
        }
        await CompareGeometry(record, "tangent-bore", null, 425 + 50 * Math.Sqrt(2) + 12 * Math.PI, 625 - 20 * Math.PI,
            curvedMesh: true);
    }

    [Test]
    [Arguments(373, 374, "two-contacts", false, 80)]
    [Arguments(383, 384, "contact-chain", true, 96.5)]
    public async Task Should_join_only_an_acyclic_component_of_touching_loops(int faceId, int shellId, string key, bool joined, double area)
    {
        var reader = Reader();
        var contacts = (await ReadRust())[$"{key}-contacts"];
        await Assert.That(contacts[0] != 0).IsEqualTo(joined);
        await Assert.That(contacts[1] != 0).IsEqualTo(!joined);
        foreach (var shape in new[] { reader.ReadPlanarFace((ulong)faceId), reader.ReadShell((ulong)shellId) })
        {
            shape.ValidateTopology(requireMatchingTrimParameters: true);
            var loopLengths = shape.Faces.Single().Loops.Select(index => shape.Loops[index].Trims.Length).ToArray();
            await Assert.That(loopLengths.SequenceEqual(contacts.Skip(2).Select(value => (int)value))).IsTrue();
            await Assert.That(shape.Loops.Length).IsEqualTo(loopLengths.Length);
            await CompareGeometry(shape, key, joined ? null : "two-contacts", area, 0);
        }
    }

    [Test]
    public async Task Should_close_circle_rims_written_with_two_coincident_vertices()
    {
        var reader = Reader();
        var record = reader.ReadSolid(437);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Vertices.Length).IsEqualTo(2);
        var rims = record.Edges.Where(edge => edge.CurveLabel is CircleRecord).ToArray();
        await Assert.That(rims.Length).IsEqualTo(2);
        foreach (var rim in rims)
        {
            await Assert.That(rim.StartVertex).IsEqualTo(rim.EndVertex);
            var sweep = ConicSplineForm.AngleAtParameter(rim.End) - ConicSplineForm.AngleAtParameter(rim.Start);
            await Assert.That(sweep).IsEqualTo(Math.Tau).Within(1e-12);
        }
        var original = reader.ReadEdge(416);
        await Assert.That(original.Start.Id).IsNotEqualTo(original.End.Id);
        await Assert.That(original.Start.Point).IsEqualTo(original.End.Point);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await CompareGeometry(record, "twin-rims", "twin-rims", 150 * Math.PI, 250 * Math.PI, curvedMesh: true);
    }

    [Test]
    public async Task Should_close_the_whole_spline_when_its_two_seam_vertices_coincide()
    {
        var reader = Reader();
        foreach (var record in new[] { reader.ReadPlanarFace(451), reader.ReadShell(452) })
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var edge = record.Edges.Single();
            await Assert.That(edge.StartVertex).IsEqualTo(0);
            await Assert.That(edge.EndVertex).IsEqualTo(0);
            await Assert.That((edge.Start, edge.End)).IsEqualTo((0d, 5d));
            await CompareGeometry(record, "twin-spline", "unit-square", 1, 0);
        }
    }

    [Test]
    public async Task Should_join_a_tolerant_corner_and_keep_the_ends_of_a_declared_short_edge_apart()
    {
        var reader = Reader();
        var record = reader.ReadShell(484);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var corner = record.Vertices.Single(vertex => vertex.Point == new Coordinate3(10, 0, 0));
        // The pinned reader joins #461 and #463 with the omitted-context reach from topology.rs::tolerance.
        await Assert.That(corner.Tolerance).IsEqualTo(.00100015);
        await CompareGeometry(record, "tolerant-corner", null, 100, 0);

        await Assert.That((await ReadRust())["protected-vertices"][0]).IsEqualTo(1d);
        Action readProtected = () => reader.ReadShell(494);
        await Assert.That(readProtected).Throws<StepGeometryException>().WithMessageMatching("*Successive uses must share*");
    }

    [Test]
    [Arguments("reversed-corner-bound", "#482=FACE_OUTER_BOUND('',#481,.T.);")]
    [Arguments("reversed-corner-face", "#483=ADVANCED_FACE('',(#482),#131,.T.);")]
    public async Task Should_join_the_authored_corner_when_its_face_use_reverses(string key, string declaration)
    {
        var source = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_faceted.stp"));
        var reversed = source.Replace(declaration, declaration.Replace(".T.", ".F.", StringComparison.Ordinal),
            StringComparison.Ordinal);
        var record = new StepGeometryReader(StepPart21.Parse(reversed), representationContextId: 1249).ReadShell(484);
        record.ValidateTopology(requireMatchingTrimParameters: true);

        var expected = (await ReadRust())[key];
        var corner = record.Vertices.Single(vertex => vertex.Point == new Coordinate3(10, 0, 0));
        var index = record.Vertices.IndexOf(corner);
        await Assert.That(record.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(record.Edges.Count(edge => edge.StartVertex == index || edge.EndVertex == index)).IsEqualTo((int)expected[2]);
        await Assert.That(corner.Point).IsEqualTo(new Coordinate3(expected[3], expected[4], expected[5]));
        await Assert.That(corner.Tolerance).IsEqualTo(expected[6]).Within(1e-19);
    }

    [Test]
    public async Task Should_keep_a_short_arc_and_refuse_a_line_whose_vertices_coincide()
    {
        var reader = Reader();
        var arc = reader.ReadEdge(506);
        await Assert.That(arc.Start.Id).IsNotEqualTo(arc.End.Id);
        await Assert.That(arc.Interval.Length).IsEqualTo(Math.Atan(1.5e-7)).Within(1e-19);
        foreach (var id in new[] { 500UL, 501UL })
        {
            Action read = () => reader.ReadEdge(id);
            await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*closed edge on a line*");
        }
    }

    [Test]
    public async Task Should_build_a_line_between_its_vertices_when_the_support_misses_them()
    {
        var reader = Reader();
        var edge = reader.ReadEdge(513);
        var segment = (LineSegment3d)edge.Curve;
        await Assert.That(segment.Start).IsEqualTo(edge.Start.Point);
        await Assert.That(segment.End).IsEqualTo(edge.End.Point);
        await Assert.That(edge.IsReversed).IsFalse();
        await Assert.That(edge.HasSenseMismatch).IsTrue();
        await Assert.That((await ReadRust())["repaired-line-reach"][0]).IsEqualTo(1d);
        foreach (var record in new[] { reader.ReadPlanarFace(520), reader.ReadShell(521) })
        {
            await Assert.That(record.Tolerance!.Value).IsEqualTo(.001);
            await Assert.That(record.Vertices.All(vertex => vertex.Tolerance == .001)).IsTrue();
            await CompareGeometry(record, "repaired-line", "aligned-lines", 100, 0);
        }
    }

    [Test]
    public async Task Should_keep_a_line_support_when_vertex_reach_covers_its_gap()
    {
        var reader = Reader();
        var edge = reader.ReadEdge(538);
        var line = (LineSegment3d)edge.Curve;
        await Assert.That(line.Start).IsEqualTo(new Point3d(0, 0, 0));
        await Assert.That(line.End).IsEqualTo(new Point3d(10, 0, 0));
        await Assert.That(edge.Start.Point.Z).IsEqualTo(.2);
        var reference = (await ReadRust())["tolerant-lines-reach"];
        await Assert.That(reference[0]).IsEqualTo(0d);
        var record = reader.ReadShell(549);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        foreach (var vertex in record.Vertices)
        {
            await Assert.That(vertex.Point.Z).IsEqualTo(.2);
            await Assert.That(vertex.Tolerance).IsEqualTo(reference[1]).Within(1e-14);
            await Assert.That(vertex.Tolerance).IsEqualTo(.3).Within(1e-14);
        }
        var json = JsonSerializer.Serialize(record);
        var restored = BrepConverter.ToRecord(BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true));
        await Assert.That(JsonSerializer.Serialize(restored)).IsEqualTo(json);
        await CompareGeometry(record, "tolerant-lines", "aligned-lines", 100, 0, meshChord: .025);
    }

    [Test]
    public async Task Should_preserve_a_tolerant_circle_and_refuse_a_vertex_beyond_its_reach()
    {
        var reader = Reader();
        var record = reader.ReadShell(557);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var vertex = record.Vertices.Single();
        var native = await ReadRust();
        await Assert.That(vertex.Point).IsEqualTo(new Coordinate3(1, 0, .002));
        await Assert.That(vertex.Tolerance).IsEqualTo(native["tolerant-circle-reach"][1]).Within(1e-15);
        await Assert.That(vertex.Tolerance).IsEqualTo(.003).Within(1e-15);
        var edge = record.Edges.Single();
        await Assert.That(edge.CurveLabel).IsTypeOf<CircleRecord>();
        await Assert.That(edge.StartVertex).IsEqualTo(edge.EndVertex);
        await Assert.That(edge.End - edge.Start).IsEqualTo(4d).Within(1e-12);
        var measured = BrepOperations.Measure(record, 1e-7);
        await Assert.That(measured.SurfaceArea).IsEqualTo(native["tolerant-circle"][5]).Within(1e-6);
        await Assert.That(measured.SurfaceArea).IsEqualTo(Math.PI).Within(1e-6);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.005)));
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo((int)native["tolerant-circle-mesh"][4]);

        await Assert.That(native["excessive-conic-gap"][0]).IsEqualTo(1d);
        Action read = () => reader.ReadEdge(560);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*beyond the allowed reach*");
    }

    [Test]
    [Arguments(573, "extrusion-up", 570)]
    [Arguments(579, "extrusion-down", 576)]
    [Arguments(591, "extrusion-nurbs", 588)]
    [Arguments(598, "extrusion-offset", 595)]
    public async Task Should_canonicalize_circular_extrusions_and_their_signed_offsets(int id, string key, int support)
    {
        var reader = Reader();
        var authored = reader.ReadSurface((ulong)support);
        if (support == 595)
            await Assert.That(authored).IsTypeOf<StepOffsetSurface>();
        else
            await Assert.That(authored).IsTypeOf<LinearExtrusionSurface3d>();
        if (support == 588)
            await Assert.That(((LinearExtrusionSurface3d)authored).Profile).IsTypeOf<BSplineCurve>();

        var record = reader.ReadSolid((ulong)id);
        var side = record.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord);
        var cylinder = (CylinderSurfaceRecord)side.SurfaceLabel!;
        var native = (await ReadRust())[$"{key}-support"];
        await Assert.That(cylinder.Radius).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(cylinder.Radius).IsEqualTo(5d).Within(1e-12);
        var origin = new Point3d(cylinder.Frame.Origin.X, cylinder.Frame.Origin.Y, cylinder.Frame.Origin.Z);
        await Assert.That(origin.OffsetFrom(new(native[1], native[2], native[3])).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(side.FirstSideIsReversed).IsFalse();

        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.ClassifyPoint(new(1, 2, 5), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(new(7, 2, 5), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await CompareGeometry(record, key, "twin-rims", 150 * Math.PI, 250 * Math.PI, curvedMesh: true);
    }

    [Test]
    public async Task Should_reject_an_intermediate_offset_that_collapses_the_basis()
    {
        await Assert.That((await ReadRust())["offset-collapse"][0]).IsEqualTo(1d);
        Action read = () => Reader().ReadShell(604);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*offset collapses*");
    }

    [Test]
    public async Task Should_read_an_offset_planar_face_through_both_face_and_solid_entry_points()
    {
        var reader = Reader();
        var disk = reader.ReadPlanarFace(611);
        disk.ValidateTopology(requireMatchingTrimParameters: true);
        var plane = (PlaneSurfaceRecord)disk.Faces.Single().Plane!;
        var native = (await ReadRust())["offset-plane"];
        await Assert.That(plane.Origin).IsEqualTo(new Coordinate3(native[0], native[1], native[2]));
        await Assert.That(plane.Origin.Z).IsEqualTo(10d);
        var area = BrepOperations.Measure(disk).SurfaceArea;
        await Assert.That(area).IsEqualTo(25 * Math.PI).Within(1e-6);
        await Assert.That(reader.ReadSolid(598).Faces.Count(face => face.Plane == plane)).IsEqualTo(1);
    }

    [Test]
    public async Task Should_recognize_a_rational_circle_and_reject_the_perturbed_profile()
    {
        var original = (BSplineCurve)Reader().ReadCurve(587);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(original, out var circle)).IsTrue();
        await Assert.That(circle.Radius).IsEqualTo(5d).Within(1e-12);
        var points = original.ControlPoints.ToArray();
        points[5] = points[5].Along(new(0, 1, 0), .001);
        var perturbed = BSplineCurve.CreateUnclamped(original.Degree, points, original.Knots, original.Weights);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(perturbed, out _)).IsFalse();
    }

    [Test]
    [Arguments(625, 637, 638, "parabola-edge", false)]
    [Arguments(645, 652, 653, "hyperbola-edge", true)]
    public async Task Should_bound_a_sheet_with_an_exact_open_conic(int edgeId, int faceId, int shellId, string key, bool hyperbola)
    {
        var reader = Reader();
        var edge = reader.ReadEdge((ulong)edgeId);
        var curve = (BSplineCurve)edge.Curve;
        await Assert.That(edge.IsReversed).IsEqualTo(hyperbola);
        await Assert.That(edge.HasSenseMismatch).IsEqualTo(hyperbola);
        await Assert.That(curve.Degree).IsEqualTo(2);
        await Assert.That(curve.Weights.Length).IsEqualTo(hyperbola ? 7 : 0);
        await Assert.That(curve.Knots.Length).IsEqualTo(hyperbola ? 10 : 6);
        var samples = (await ReadRust())[$"{key}-samples"];
        await Assert.That(edge.Interval.Min).IsEqualTo(samples[0]).Within(1e-12);
        await Assert.That(edge.Interval.Max).IsEqualTo(samples[1]).Within(1e-12);
        for (var k = 0; k <= 12; k++)
        {
            var station = edge.Interval.Evaluate(k / 12d);
            var point = curve.Evaluate(station);
            var expected = new Point3d(samples[2 + 3 * k], samples[3 + 3 * k], samples[4 + 3 * k]);
            await Assert.That(point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-12);
            var x = point.X - 1;
            var y = point.Y - 2;
            var residual = hyperbola ? x * x - y * y - 1 : y * y - 2 * x;
            await Assert.That(residual).IsEqualTo(0d).Within(1e-12);
        }

        var record = reader.ReadShell((ulong)shellId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var standalone = reader.ReadPlanarFace((ulong)faceId);
        var standaloneEdge = standalone.Edges.Single(candidate => candidate.Curve is SplineCurveRecord);
        var shellEdge = record.Edges.Single(candidate => candidate.Curve is SplineCurveRecord);
        await Assert.That((standaloneEdge.Start, standaloneEdge.End)).IsEqualTo((shellEdge.Start, shellEdge.End));
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        var area = hyperbola ? Math.Cosh(1.5) * Math.Sinh(1.5) - 1.5 : 2.25;
        var measure = BrepOperations.Measure(record, 1e-7);
        var native = await ReadRust();
        await Assert.That(measure.SurfaceArea).IsEqualTo(area).Within(1e-6);
        await Assert.That(measure.SurfaceArea).IsEqualTo(native[key][5]).Within(1e-6);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.005)));
        var expectedMesh = native[$"{key}-mesh"];
        await Assert.That(mesh.InvalidEdges).IsEqualTo((int)expectedMesh[3]);
        await Assert.That(mesh.Euler).IsEqualTo((int)expectedMesh[4]);
        await Assert.That(mesh.Area).IsEqualTo(expectedMesh[5]).Within(.01 * area);
    }

    [Test]
    public async Task Should_bound_a_proper_open_conic_replica_and_a_parabola_beyond_its_evaluator_domain()
    {
        var reader = Reader();
        var original = reader.ReadEdge(625);
        var moved = reader.ReadEdge(677);
        var transform = reader.ReadTransformation(671);
        await Assert.That(moved.Interval).IsEqualTo(original.Interval);
        for (var i = 0; i <= 4; i++)
        {
            var t = moved.Interval.Evaluate(i / 4d);
            var expected = transform.Transform(original.Curve.Evaluate(t));
            await Assert.That(moved.Curve.Evaluate(t).OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-12);
        }
        var far = reader.ReadEdge(684);
        await Assert.That(far.Interval).IsEqualTo(new ParameterInterval(1200, 1201));
        await Assert.That(far.Curve.Evaluate(1200.5).X).IsEqualTo(1 + .5 * 1200.5 * 1200.5).Within(1e-9);
    }

    [Test]
    public async Task Should_refuse_closed_overlong_and_off_support_open_conic_edges()
    {
        var reader = Reader();
        Action closed = () => reader.ReadEdge(660);
        Action overlong = () => reader.ReadEdge(663);
        Action offSupport = () => reader.ReadEdge(666);
        await Assert.That(closed).Throws<StepGeometryException>().WithMessageMatching("*cannot be closed*");
        await Assert.That(overlong).Throws<NotSupportedException>().WithMessageMatching("*more than 64*");
        await Assert.That(offSupport).Throws<StepGeometryException>().WithMessageMatching("*beyond the allowed reach*");
    }

    [Test]
    [Arguments(705, 704, 703, "extruded-line", 1)]
    [Arguments(883, 882, 881, "extruded-polyline", 1)]
    [Arguments(731, 730, 713, "extruded-spline", 2)]
    public async Task Should_bound_a_line_or_spline_extrusion_in_its_original_parameters(int shellId, int faceId,
        int surfaceId, string key, int degree)
    {
        var reader = Reader();
        var authored = (LinearExtrusionSurface3d)reader.ReadSurface((ulong)surfaceId);
        var record = reader.ReadShell((ulong)shellId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var portable = record.Faces.Single().Surface!;
        var spline = (BSplineSurface)SurfaceConverter.ToKernel(portable);
        await Assert.That(spline.DegreeU).IsEqualTo(degree);
        await Assert.That(spline.DegreeV).IsEqualTo(1);
        var native = (await ReadRust())[$"{key}-domain"];
        await Assert.That(spline.DomainU.Start).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(spline.DomainU.End).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That(spline.DomainV.Start).IsEqualTo(native[2]).Within(1e-12);
        await Assert.That(spline.DomainV.End).IsEqualTo(native[3]).Within(1e-12);
        var u = authored.Profile switch { Polyline3d => .375, Line3d => 1.5, _ => .625 };
        const double v = .75;
        var (expected, tangent, direction) = authored.EvaluateWithDerivatives(u, v);
        var (point, du, dv) = spline.EvaluateWithDerivatives(u, v);
        await Assert.That(point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(du.Subtract(tangent).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(dv.Subtract(direction).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(JsonSerializer.Serialize(reader.ReadSplineFace((ulong)faceId).Faces.Single().Surface))
            .IsEqualTo(JsonSerializer.Serialize(portable));
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        var area = degree == 1 ? 50 : 4 * (1.5 * Math.Sqrt(3.25) + Math.Asinh(1.5));
        await CompareGeometry(record, key, key, area, 0, curvedMesh: true, matchBoundarySubdivision: degree == 1);
    }

    [Test]
    public async Task Should_reject_an_extrusion_parallel_to_its_line_profile()
    {
        await Assert.That((await ReadRust())["extruded-parallel"][0]).IsEqualTo(1d);
        Action read = () => Reader().ReadShell(708);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*parallel to its line profile*");
    }

    [Test]
    [Arguments(789, 752, "extruded-half-ellipse", true)]
    [Arguments(799, 752, "extruded-full-ellipse", false)]
    [Arguments(871, 852, "extruded-oblique-ellipse", false)]
    [Arguments(802, 800, "extruded-parabola", false)]
    [Arguments(836, 834, "extruded-hyperbola", false)]
    public async Task Should_assemble_a_bounded_conic_extrusion(int id, int supportId, string key, bool solid)
    {
        var reader = Reader();
        var record = solid ? reader.ReadSolid((ulong)id) : reader.ReadShell((ulong)id);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var surface = record.Faces.Single(face => face.Surface is not null).Surface!;
        var spline = (BSplineSurface)SurfaceConverter.ToKernel(surface);
        var native = (await ReadRust())[$"{key}-domain"];
        await Assert.That(spline.DomainU.Start).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(spline.DomainU.End).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That(spline.DomainV.Start).IsEqualTo(native[2]).Within(1e-12);
        await Assert.That(spline.DomainV.End).IsEqualTo(native[3]).Within(1e-12);
        await Assert.That(!spline.Weights.IsEmpty).IsEqualTo(native[4] == 1);
        var source = (LinearExtrusionSurface3d)reader.ReadSurface((ulong)supportId);
        foreach (var u in new[] { -.41, .28, .73 })
        {
            var chartU = u;
            if (source.Profile is Ellipse3d)
            {
                var parameter = ConicSplineForm.ParameterAtAngle(u);
                var middle = .5 * (spline.DomainU.Start + spline.DomainU.End);
                chartU = parameter + 4 * Math.Round((middle - parameter) / 4);
            }
            const double v = .8;
            var (point, _, dv) = spline.EvaluateWithDerivatives(chartU, v);
            var profilePoint = point.Along(source.TranslationPerUnit, -v);
            var originalU = source.Profile is StepTrimmedCurve { Basis: Hyperbola3d hyperbola }
                ? hyperbola.GetParameterCandidate(profilePoint) : u;
            await Assert.That(point.OffsetFrom(source.Evaluate(originalU, v)).Length).IsLessThanOrEqualTo(1e-12);
            await Assert.That(dv.Subtract(source.TranslationPerUnit).Length).IsLessThanOrEqualTo(1e-12);
        }

        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(solid);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        if (solid)
        {
            var pcurve = reader.ReadParameterCurve(843);
            var authoredPoint = pcurve.EvaluateOnSurface(.25);
            await Assert.That(authoredPoint.OffsetFrom(source.Evaluate(-Math.PI / 4, 0)).Length).IsLessThanOrEqualTo(1e-12);
            await Assert.That(body.ClassifyPoint(new(3, 0, 2), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
            await Assert.That(body.ClassifyPoint(new(-3, 0, 2), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        }
    }

    [Test]
    public async Task Should_recover_spatial_trims_on_a_hyperbola_with_independent_knot_spans()
    {
        var native = await ReadRust();
        await Assert.That(native["extruded-hyperbola-unmatched"][0]).IsEqualTo(1d);
        var record = Reader().ReadShell(829);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var surface = record.Faces.Single().Surface!;
        await Assert.That(surface.KnotsU[0]).IsLessThan(-1.5);
        await Assert.That(surface.KnotsU[^1]).IsGreaterThan(1.5);
        var measure = BrepOperations.Measure(record, 1e-7);
        await Assert.That(measure.Volume).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_offset_along_the_authored_normal_of_a_reversed_circular_profile()
    {
        var reader = Reader();
        var offset = (StepOffsetSurface)reader.ReadSurface(892);
        var (_, du, dv) = offset.Basis.EvaluateWithDerivatives(0, 0);
        await Assert.That(du.Cross(dv).X).IsLessThan(0d);
        await Assert.That(offset.Evaluate(0, 0).X).IsEqualTo(6d).Within(1e-12);

        var native = await ReadRust();
        await Assert.That(native["extruded-reversed-trim-offset"][0]).IsEqualTo(1d);
        var record = reader.ReadSolid(895);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var side = record.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord);
        await Assert.That(((CylinderSurfaceRecord)side.SurfaceLabel!).Radius).IsEqualTo(5d);
        await Assert.That(side.FirstSideIsReversed).IsFalse();
        await CompareGeometry(record, "extrusion-offset", "twin-rims", 150 * Math.PI, 250 * Math.PI, curvedMesh: true);
    }

    [Test]
    [Arguments(945, 912, "revolved-frustum-up-seam", false, 1)]
    [Arguments(946, 913, "revolved-frustum-down-seam", false, -1)]
    [Arguments(947, 912, "revolved-frustum-up-band", true, 1)]
    [Arguments(948, 913, "revolved-frustum-down-band", true, -1)]
    public async Task Should_bound_a_revolved_line_and_reuse_or_insert_its_seam(int solidId, int supportId,
        string key, bool inserted, int axisSign)
    {
        var reader = Reader();
        var original = (PlacedRevolutionSurface3d)reader.ReadSurface((ulong)supportId);
        await Assert.That(original.Profile).IsTypeOf<Line3d>();
        var record = reader.ReadSolid((ulong)solidId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single(candidate => candidate.SurfaceLabel is PlacedRevolutionSurfaceRecord);
        var revolution = (PlacedRevolutionSurfaceRecord)face.SurfaceLabel!;
        var profile = (SplineCurveRecord)revolution.Profile;
        var native = (await ReadRust())[$"{key}-profile"];
        await Assert.That(profile.Degree).IsEqualTo(1);
        await Assert.That(profile.Knots[0]).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(profile.Knots[^1]).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That(revolution.AxisDirection.Z).IsEqualTo(native[2]);
        await Assert.That(revolution.AxisDirection.Z).IsEqualTo((double)axisSign);
        await Assert.That(revolution.ProfileParameterFirst).IsEqualTo(native[3] == 1);
        var seam = record.Loops[face.Loops.Single()].Trims.Where(trim => trim.Edge.HasValue)
            .GroupBy(trim => trim.Edge!.Value).Single(uses => uses.Count() == 2);
        await Assert.That(seam.Select(trim => trim.IsReversed).Distinct().Count()).IsEqualTo(2);
        await Assert.That(record.Edges[seam.Key].Curve is SplineCurveRecord).IsEqualTo(inserted);
        await Assert.That(inserted).IsEqualTo(native[4] == 1);

        var restored = (PlacedRevolutionSurface3d)SurfaceConverter.ToKernel(revolution);
        var (point, du, dv) = restored.EvaluateWithDerivatives(.7, .25);
        var (expected, tangent, meridian) = original.EvaluateWithDerivatives(.7, .25);
        await Assert.That(point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(du.Subtract(tangent).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(dv.Subtract(meridian).Length).IsLessThanOrEqualTo(1e-12);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.ClassifyPoint(new(2, 0, 2), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(new(4.5, 0, 2), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await CompareGeometry(record, key, "revolved-frustum", Math.PI * (34 + 8 * Math.Sqrt(20)), 196 * Math.PI / 3, curvedMesh: true);
    }

    [Test]
    [Arguments(974, "revolved-ellipse", "revolved-ellipse", true, false, false)]
    [Arguments(1041, "revolved-ellipse", "revolved-ellipse", true, false, false)]
    [Arguments(1000, "revolved-parabola", "revolved-parabola", false, true, true)]
    [Arguments(1006, "revolved-quadratic", "revolved-parabola", false, true, true)]
    [Arguments(1039, "revolved-hyperbola", "revolved-hyperbola", true, true, false)]
    public async Task Should_assemble_a_revolution_with_a_nonlinear_meridian(int id, string key, string cppKey,
        bool rational, bool solid, bool pole)
    {
        var reader = Reader();
        var record = solid ? reader.ReadSolid((ulong)id) : reader.ReadShell((ulong)id);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single(candidate => candidate.SurfaceLabel is PlacedRevolutionSurfaceRecord);
        var label = (PlacedRevolutionSurfaceRecord)face.SurfaceLabel!;
        var support = (PlacedRevolutionSurface3d)SurfaceConverter.ToKernel(label);
        var meridian = (BSplineCurve)support.Profile;
        var rust = await ReadRust();
        var native = rust[$"{key}-profile"];
        await Assert.That(meridian.DomainStart).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(meridian.DomainEnd).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That(label.ProfileParameterFirst).IsEqualTo(native[3] == 1);
        await Assert.That(!meridian.Weights.IsEmpty).IsEqualTo(rational);
        await Assert.That(rational).IsEqualTo(native[5] == 1);
        var trims = record.Loops[face.Loops.Single()].Trims;
        var seam = trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        if (cppKey == "revolved-ellipse")
        {
            await Assert.That(rust["revolved-ellipse-band-refusal"][0]).IsEqualTo(1d);
            await Assert.That(record.Edges[seam.Key!.Value].CurveLabel is EllipseRecord).IsEqualTo(id == 1041);
        }
        await Assert.That(trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(pole ? 1 : 0);
        if (pole)
        {
            var vertex = trims.Single(trim => trim.SingularVertex.HasValue).SingularVertex!.Value;
            await Assert.That(record.Vertices[vertex].Point).IsEqualTo(new Coordinate3(0, 0, 0));
        }

        for (var i = 0; i <= 4; i++)
        {
            var v = support.ProfileDomain.Evaluate(i / 4d);
            var expected = new Point3d(native[6 + 3 * i], native[7 + 3 * i], native[8 + 3 * i]);
            await Assert.That(meridian.Evaluate(v).OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-12);
            var (point, du, _) = support.EvaluateWithDerivatives(.55, v);
            var radius = double.Hypot(point.X, point.Y);
            var residual = cppKey switch
            {
                "revolved-ellipse" => .25 * (radius - 8) * (radius - 8) + point.Z * point.Z - 1,
                "revolved-hyperbola" => .25 * radius * radius - point.Z * point.Z - 1,
                _ => point.Z - .5 * radius * radius,
            };
            await Assert.That(residual).IsEqualTo(0d).Within(1e-12);
            await Assert.That(du.Subtract(new Vector3d(-point.Y, point.X, 0)).Length).IsLessThanOrEqualTo(1e-12);
        }

        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(solid);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        if (solid)
            await Assert.That(body.ClassifyPoint(new(.4, .2, .8), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
    }

    [Test]
    public async Task Should_clip_a_revolved_ellipse_inside_its_quarter_arcs()
    {
        const string key = "revolved-ellipse-poles";
        var reader = Reader();
        var record = reader.ReadSolid(1065);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        var label = (PlacedRevolutionSurfaceRecord)face.SurfaceLabel!;
        var revolution = (PlacedRevolutionSurface3d)SurfaceConverter.ToKernel(label);
        var domain = revolution.ProfileDomain;
        var native = (await ReadRust())[$"{key}-profile"];
        var angle = Math.Asin(1d / 3);
        await Assert.That(domain.Min).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(domain.Max).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That(domain.Min).IsEqualTo(ConicSplineForm.ParameterAtAngle(-angle)).Within(1e-12);
        await Assert.That(domain.Max).IsEqualTo(ConicSplineForm.ParameterAtAngle(Math.PI + angle)).Within(1e-12);
        for (var i = 0; i <= 4; i++)
        {
            var expected = new Point3d(native[6 + 3 * i], native[7 + 3 * i], native[8 + 3 * i]);
            await Assert.That(revolution.Profile.Evaluate(domain.Evaluate(i / 4d)).OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-12);
        }
        var trims = record.Loops[face.Loops.Single()].Trims;
        var heights = trims.Where(trim => trim.SingularVertex.HasValue)
            .Select(trim => record.Vertices[trim.SingularVertex!.Value].Point.Z).Order().ToArray();
        await Assert.That(heights.Length).IsEqualTo(2);
        await Assert.That(heights[0]).IsEqualTo(-5 * Math.Cos(angle)).Within(1e-12);
        await Assert.That(heights[1]).IsEqualTo(5 * Math.Cos(angle)).Within(1e-12);
        await Assert.That(trims.Count(trim => trim.Edge == 0)).IsEqualTo(2);
        await Assert.That(record.Edges[0].Curve).IsTypeOf<HomogeneousSplineCurveRecord>();

        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.ClassifyPoint(new(1, 0, 0), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(new(4.5, 0, 0), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
    }

    [Test]
    [Arguments(1089, 1075, "polyline-across", 3.25d, 4.75d, false, false)]
    [Arguments(1090, 1076, "polyline-across-reverse", 3.25d, 4.75d, true, false)]
    [Arguments(1110, 1092, "polyline-at-seam", 0d, 4d, false, true)]
    [Arguments(1111, 1093, "polyline-restarted", 3.25d, 7.25d, false, false)]
    [Arguments(1112, 1097, "polyline-loop-of-open", 1d, 5d, false, true)]
    [Arguments(1135, 1125, "polyline-open-tolerant", .25d, 1.75d, false, true)]
    public async Task Should_build_planar_sheets_with_vertex_bounded_polyline_edges(int shellId, int edgeId, string key,
        double first, double last, bool reversed, bool preservesPolyline)
    {
        var reader = Reader();
        var edge = reader.ReadEdge((ulong)edgeId);
        var native = (await ReadRust())[$"{key}-span"];
        await Assert.That(edge.IsReversed).IsEqualTo(reversed);
        await Assert.That(edge.HasSenseMismatch).IsEqualTo(edgeId == 1125);
        await Assert.That(edge.Curve is Polyline3d).IsEqualTo(preservesPolyline);
        await Assert.That(preservesPolyline).IsEqualTo(native[2] == 1);
        await Assert.That(edge.Interval.Min).IsEqualTo(first).Within(1e-13);
        await Assert.That(edge.Interval.Max).IsEqualTo(last).Within(1e-13);
        await Assert.That(edge.Interval.Min).IsEqualTo(native[0]).Within(1e-10);
        await Assert.That(edge.Interval.Max).IsEqualTo(native[1]).Within(1e-10);
        for (var i = 0; i <= 8; i++)
        {
            var parameter = edge.Interval.Evaluate(i / 8d);
            var expected = new Point3d(native[4 + 3 * i], native[5 + 3 * i], native[6 + 3 * i]);
            await Assert.That(edge.Curve.Evaluate(parameter).OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-8);
        }

        var record = reader.ReadShell((ulong)shellId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var boundary = record.Edges.Single(candidate => candidate.Curve is PolylineRecord or SplineCurveRecord);
        await Assert.That(boundary.Curve is PolylineRecord).IsEqualTo(preservesPolyline);
        if (edgeId == 1125)
        {
            var raised = record.Vertices.Max(vertex => vertex.Tolerance);
            await Assert.That(raised).IsEqualTo(native[3]).Within(1e-8);
            await Assert.That(raised).IsEqualTo(.003).Within(1e-13);
        }
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        if (edgeId == 1092)
        {
            var ray = body.RayFire(new(10, 5, -1), new(0, 0, 1));
            await Assert.That(ray.Hit?.Kind).IsEqualTo(BrepRayHitKind.Edge);
            await Assert.That(ray.Hit!.Value.Point.OffsetFrom(new(10, 5, 0)).Length).IsLessThanOrEqualTo(1e-12);
        }
        var whole = edge.Interval.Length == 4;
        await CompareGeometry(record, key, whole ? "polyline-square" : "polyline-corner", whole ? 100 : 28.125, 0,
            curvedMesh: true, matchBoundarySubdivision: false);
    }

    [Test]
    public async Task Should_preserve_a_transformed_polyline_edge_and_reject_invalid_supports()
    {
        var reader = Reader();
        var replica = reader.ReadEdge(1165);
        await Assert.That(replica.Curve).IsTypeOf<Polyline3d>();
        await Assert.That(replica.Interval).IsEqualTo(new ParameterInterval(.25, 1.75));
        var parent = reader.ReadCurve(1120);
        var transform = reader.ReadTransformation(671);
        for (var i = 0; i <= 4; i++)
        {
            var t = replica.Interval.Evaluate(i / 4d);
            await Assert.That(replica.Curve.Evaluate(t).OffsetFrom(transform.Transform(parent.Evaluate(t))).Length).IsLessThanOrEqualTo(1e-12);
        }
        var native = (await ReadRust())["polyline-errors"];
        await Assert.That(native).IsEquivalentTo(new[] { 1d, 1d });
        Action repeated = () => reader.ReadEdge(1141);
        Action off = () => reader.ReadEdge(1144);
        await Assert.That(repeated).Throws<StepGeometryException>().WithMessageMatching("*consecutive repeated points*");
        await Assert.That(off).Throws<StepGeometryException>().WithMessageMatching("*beyond the allowed reach*");
    }

    [Test]
    [Arguments(1175, 1170, "spline-circle-disk", 0d, 4d, true, true)]
    [Arguments(1197, 1182, "spline-circle-quarter", 10d, 30d, true, false)]
    [Arguments(1198, 1183, "spline-circle-sense-fallback", 10d, 30d, false, false)]
    [Arguments(1213, 1208, "spline-circle-authored-uv", 10d, 30d, false, false)]
    [Arguments(1226, 1221, "spline-circle-unrolled", 1d, 5d, false, true)]
    public async Task Should_assemble_a_spline_circle_in_the_appropriate_parameter_chart(int shellId, int edgeId, string key,
        double min, double max, bool canonical, bool disk)
    {
        var reader = Reader();
        var source = reader.ReadEdge((ulong)edgeId);
        await Assert.That(source.Curve).IsTypeOf<BSplineCurve>();
        await Assert.That(source.Interval.Min).IsEqualTo(min).Within(1e-12);
        await Assert.That(source.Interval.Max).IsEqualTo(max).Within(1e-12);
        await Assert.That(source.HasSenseMismatch).IsEqualTo(edgeId == 1183);
        await Assert.That(source.CircularForm.HasValue).IsEqualTo(canonical);
        var record = reader.ReadShell((ulong)shellId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var edge = record.Edges.Single(candidate => candidate.Curve is SplineCurveRecord or HomogeneousSplineCurveRecord);
        await Assert.That(edge.CurveLabel is CircleRecord).IsEqualTo(canonical);
        if (edge.CurveLabel is CircleRecord circle)
        {
            await Assert.That(circle.Radius).IsEqualTo(5d).Within(1e-12);
            await Assert.That(edge.End - edge.Start).IsEqualTo(disk ? 4d : 1d).Within(1e-12);
        }
        else
        {
            await Assert.That(edge.Start).IsEqualTo(min).Within(1e-12);
            await Assert.That(edge.End).IsEqualTo(max).Within(1e-12);
        }
        var native = (await ReadRust())[$"{key}-edge"];
        await Assert.That(native[0] == 1).IsEqualTo(canonical || edgeId == 1208);
        var modeled = BrepConverter.ReadCurve(edge.Curve);
        var interval = new ParameterInterval(edge.Start, edge.End);
        for (var i = 0; i <= 2; i++)
        {
            var sample = modeled.Evaluate(interval.Evaluate(i / 2d));
            var expected = new Point3d(native[3 + 3 * i], native[4 + 3 * i], native[5 + 3 * i]);
            await Assert.That(sample.OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-11);
            await Assert.That(sample.OffsetFrom(source.Curve.Evaluate(source.Interval.Evaluate(i / 2d))).Length).IsLessThanOrEqualTo(1e-11);
        }
        if (edgeId == 1208)
        {
            var trim = record.Loops[0].Trims.Single(candidate => candidate.Edge.HasValue && record.Edges[candidate.Edge.Value] == edge);
            var uv = UvCurveConverter.ReadCurve((UvCurveRecord)trim.ParameterCurve);
            await Assert.That(uv.DomainStart).IsEqualTo(10d);
            await Assert.That(uv.DomainEnd).IsEqualTo(30d);
            var authoredUv = reader.ReadParameterCurve(1206);
            foreach (var t in new[] { 10d, 15, 20, 25, 30 })
            {
                var point = uv.Evaluate(t);
                var expected = authoredUv.Evaluate(t);
                await Assert.That(double.Hypot(point.X - expected.X, point.Y - expected.Y)).IsLessThanOrEqualTo(1e-12);
            }
        }
        var json = JsonSerializer.Serialize(record);
        var restored = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(restored))).IsEqualTo(json);
        var area = disk ? 25 * Math.PI : 12.5 * (Math.PI / 2 - 1);
        await CompareGeometry(record, key, disk ? "spline-circle-disk" : "spline-circle-quarter", area, 0,
            curvedMesh: true, matchBoundarySubdivision: false);
    }

    [Test]
    public async Task Should_keep_closed_edge_sense_and_refuse_absent_or_ambiguous_spline_turns()
    {
        var reader = Reader();
        var reversed = reader.ReadEdge(1176);
        await Assert.That(reversed.CircularForm.HasValue).IsTrue();
        await Assert.That(reversed.IsReversed).IsTrue();
        await Assert.That(reversed.Interval).IsEqualTo(new ParameterInterval(0, 4));
        var native = (await ReadRust())["spline-circle-loop-errors"];
        await Assert.That(native).IsEquivalentTo(new[] { 1d, 1d });
        foreach (var id in new[] { 1231UL, 1241UL })
        {
            Action read = () => reader.ReadEdge(id);
            await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*exactly two passes*");
        }
    }

    [Test]
    public async Task Should_reject_extrusion_in_the_conic_profile_plane()
    {
        await Assert.That((await ReadRust())["extruded-coplanar"][0]).IsEqualTo(1d);
        Action read = () => Reader().ReadShell(832);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*lies in its conic profile plane*");
    }

    [Test]
    public async Task Should_bound_winding_and_overlapping_conic_profile_walks()
    {
        var turn = Enumerable.Range(0, 9).Select(i => Math.Tau * i / 8).ToArray();
        var winding = StepGeometryReader.ClosedExtrusionProfileSpan([turn], [], []);
        await Assert.That(winding).IsEqualTo(new ParameterInterval(0, Math.Tau));
        var half = turn.Take(5).ToArray();
        var partial = StepGeometryReader.ClosedExtrusionProfileSpan([half.Concat(half.Reverse())], [], []);
        var margin = .1 * Math.PI + .001;
        await Assert.That(Math.IEEERemainder(partial.Min + margin, Math.Tau)).IsEqualTo(0d).Within(1e-12);
        await Assert.That(partial.Length - 2 * margin).IsEqualTo(Math.PI).Within(1e-12);

        double[] shortWalk = [0, .5, 1, .5, 0];
        var almostFull = Enumerable.Range(0, 9).Select(i => 1.5 + (Math.Tau - .3) * i / 8).ToArray();
        var overlapping = StepGeometryReader.ClosedExtrusionProfileSpan([shortWalk, almostFull.Concat(almostFull.Reverse())], [], []);
        await Assert.That(PeriodicParameterMath.PositiveRemainder(overlapping.Min, Math.Tau)).IsEqualTo(1.425).Within(1e-12);
        await Assert.That(overlapping.Length).IsEqualTo(Math.Tau - .15).Within(1e-12);
        var authoredSeam = StepGeometryReader.ClosedExtrusionProfileSpan([turn], [.7, .7 + Math.Tau], []);
        await Assert.That(authoredSeam).IsEqualTo(new ParameterInterval(.7, .7 + Math.Tau));
    }

    [Test]
    public async Task Should_refuse_nonplanar_and_degenerate_polygon_faces()
    {
        var reader = Reader();
        var reference = (await ReadRust())["errors"];
        var malformed = new[] { (72UL, "*nonplanar*"), (76UL, "*side of no length*"), (79UL, "*at least three points*") };
        for (var i = 0; i < malformed.Length; i++)
        {
            var (id, cause) = malformed[i];
            await Assert.That(reference[i]).IsEqualTo(1d);
            Action read = () => reader.ReadPlanarFace(id);
            await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching(cause);
        }
    }

    private static async Task CompareGeometry(BrepRecord record, string key, string? cppKey, double area, double volume,
        int standaloneMeshVertices = 0, bool curvedMesh = false, double meshChord = .005, bool matchBoundarySubdivision = true)
    {
        var rust = await ReadRust();
        var solid = rust[key];
        await Assert.That(record.Vertices.Length).IsEqualTo((int)solid[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)solid[1]);
        await Assert.That(record.Faces.Length).IsEqualTo((int)solid[2]);
        await Assert.That(record.Shells.Length).IsEqualTo((int)solid[3]);
        await Assert.That(record.Regions.Length).IsEqualTo((int)solid[4]);
        var measure = BrepOperations.Measure(record, 1e-7);
        foreach (var (targetArea, targetVolume) in new[] { (area, volume), (solid[5], solid[6]) })
        {
            if (curvedMesh)
            {
                await Assert.That(measure.SurfaceArea).IsEqualTo(targetArea).Within(1e-6 * area);
                await Assert.That(measure.Volume).IsEqualTo(targetVolume).Within(1e-6 * volume);
            }
            else
            {
                await GeometryAssert.Close(measure.SurfaceArea, targetArea, $"{key} area");
                await GeometryAssert.Close(measure.Volume, targetVolume, $"{key} volume");
            }
        }
        if (cppKey is not null)
        {
            if (curvedMesh)
            {
            }
            else
            {
            }
        }
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(meshChord) { RefineSurfaceInterior = curvedMesh });
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        var expected = rust[$"{key}-mesh"];
        if (matchBoundarySubdivision)
            await Assert.That(observed.OpenEdges).IsEqualTo((int)expected[2]);
        else
            await Assert.That(observed.OpenEdges > 0).IsEqualTo(expected[2] > 0);
        await Assert.That(observed.InvalidEdges).IsEqualTo((int)expected[3]);
        // TessellateAll indexes standalone vertices in addition to the welded triangles.
        var usedVertexCount = mesh.Triangles.SelectMany(triangle => new[] { triangle.A, triangle.B, triangle.C }).Distinct().Count();
        await Assert.That(mesh.Vertices.Length - usedVertexCount).IsEqualTo(standaloneMeshVertices);
        await Assert.That(observed.Euler - standaloneMeshVertices).IsEqualTo((int)expected[4]);
        if (curvedMesh)
        {
            await Assert.That(observed.Area).IsEqualTo(expected[5]).Within(.002 * area);
            if (observed.OpenEdges == 0)
                await Assert.That(observed.Volume).IsEqualTo(expected[6]).Within(.002 * volume);
        }
        else
        {
            await GeometryAssert.Close(observed.Area, expected[5], $"{key} mesh area");
            await GeometryAssert.Close(observed.Volume, expected[6], $"{key} mesh volume");
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("step_faceted", "TEDTOOLKIT_STEP_FACETED_SOLIDCORE_REFERENCE");

    private static StepGeometryReader Reader() =>
        new(StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_faceted.stp"))));
}
