using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSolidReaderTests
{
    // Adapts the near-right cone assembly regression in SolidCore's assembly_tests.rs.
    [Test]
    [Arguments(47, 45, 44, "flat-cone", 30d)]
    [Arguments(51, 49, 48, "flat-cone-negative", 30d)]
    [Arguments(55, 53, 52, "flat-cone-limit", 30d)]
    [Arguments(60, 58, 52, "flat-cone-offset", 30d - 1e-9)]
    public async Task Should_assemble_a_flat_cone_as_the_oriented_top_plane(int solidId, int faceId, int coneId, string key, double height)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_flat_cones.stp")), 70);
        await Assert.That(reader.ReadAnalyticSurface((ulong)coneId)).IsTypeOf<ConeSurface3d>();
        var record = reader.ReadSolid((ulong)solidId);
        var native = await SolidCoreReference.ReadObservations("step_solid", "TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE");
        var rust = native[key];
        foreach (var face in new[] { reader.ReadPlanarFace((ulong)faceId).Faces.Single(), record.Faces[5] })
        {
            await Assert.That(face.FirstSideIsReversed).IsFalse();
            await Assert.That(face.Plane).IsTypeOf<PlaneSurfaceRecord>();
            var plane = (PlaneSurfaceRecord)face.Plane!;
            await Assert.That(plane.Origin).IsEqualTo(new Coordinate3(5, 10, height));
            await Assert.That(plane.Origin.Z).IsEqualTo(native[$"{key}-height"][0]).Within(1e-12);
            await Assert.That(plane.AxisU).IsEqualTo(new Coordinate3(1, 0, 0));
            await Assert.That(plane.AxisV).IsEqualTo(new Coordinate3(0, 1, 0));
        }

        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await CheckIncidenceCounts(record, rust);
        var measures = BrepOperations.Measure(record, 1e-7);
        foreach (var (area, volume) in new[] { (2200d, 6000d), (rust[5], rust[6]) })
        {
            await Assert.That(measures.SurfaceArea).IsEqualTo(area).Within(1e-6);
            await Assert.That(measures.Volume).IsEqualTo(volume).Within(1e-6);
        }

        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.005)));
        var rustMesh = native[$"{key}-mesh"];
        await Assert.That(mesh.OpenEdges).IsEqualTo((int)rustMesh[2]);
        await Assert.That(mesh.InvalidEdges).IsEqualTo((int)rustMesh[3]);
        await Assert.That(mesh.Euler).IsEqualTo((int)rustMesh[4]);
        await Assert.That(mesh.Area).IsEqualTo(rustMesh[5]).Within(1e-6);
        await Assert.That(mesh.Volume).IsEqualTo(rustMesh[6]).Within(1e-6);
    }

    [Test]
    [Arguments(62, 77, "flat-cone-apex-rejected")]
    [Arguments(66, 67, "flat-cone-boundary-rejected")]
    public async Task Should_keep_the_cone_when_its_apex_or_boundary_is_outside_planar_tolerance(int faceId, int shellId, string key)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_flat_cones.stp")), 70);
        Action read = () => reader.ReadPlanarFace((ulong)faceId);
        await Assert.That(read).Throws<NotSupportedException>();
        Action assemble = () => reader.ReadShell((ulong)shellId);
        await Assert.That(assemble).Throws<StepGeometryException>();
        var native = await SolidCoreReference.ReadObservations("step_solid", "TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE");
        await Assert.That(native[key][0]).IsEqualTo(1d);
    }

    [Test]
    [Arguments(73, "flat-cone-right-angle-rejected")]
    [Arguments(76, "flat-cone-angle-guard-rejected")]
    public async Task Should_enforce_the_STEP_cone_angle_limit_before_face_assembly(int shellId, string key)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_flat_cones.stp")), 70);
        Action read = () => reader.ReadShell((ulong)shellId);
        await Assert.That(read).Throws<StepGeometryException>();
        var native = await SolidCoreReference.ReadObservations("step_solid", "TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE");
        await Assert.That(native[key][0]).IsEqualTo(1d);
    }

    [Test]
    public async Task Should_import_the_pinned_solid_with_plane_caps_and_analytic_sides()
    {
        var reader = CylinderReader(Source("closed-spline-cylinder.step"));
        var record = reader.ReadSolid(82);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var kernel = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(kernel.IsManifoldSolid).IsTrue();
        var restored = BrepConverter.ToRecord(kernel);
        await Assert.That(JsonSerializer.Serialize(restored)).IsEqualTo(json);
        var native = await SolidCoreReference.ReadObservations("step_solid", "TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE");
        var rust = native["closed-cylinder"];
        await Assert.That(restored.Vertices.Length).IsEqualTo((int)rust[0]);
        await Assert.That(restored.Edges.Length).IsEqualTo((int)rust[1]);
        var circularRims = restored.Edges.Count(edge => edge.CurveLabel is CircleRecord);
        await Assert.That(circularRims).IsEqualTo(2);
        await Assert.That(circularRims).IsEqualTo((int)native["closed-cylinder-circle-labels"][0]);
        await Assert.That(restored.Faces.Length).IsEqualTo((int)rust[2]);
        await Assert.That(restored.Faces.Count(face => face.Plane is not null)).IsEqualTo(2);
        await Assert.That(restored.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord)).IsEqualTo(2);
        await Assert.That(restored.Shells.Length).IsEqualTo((int)rust[3]);
        await Assert.That(restored.Regions.Length).IsEqualTo((int)rust[4]);

        const double tolerance = 1e-7;
        var measures = BrepOperations.Measure(restored, tolerance);
        await Assert.That(measures.SolidCount).IsEqualTo(1);
        await Assert.That(measures.VoidCount).IsEqualTo(0);
        foreach (var (area, volume) in new[] { (6 * Math.PI, 2 * Math.PI), (rust[5], rust[6]) })
        {
            await Assert.That(measures.SurfaceArea).IsEqualTo(area).Within(tolerance * area);
            await Assert.That(measures.Volume).IsEqualTo(volume).Within(tolerance * volume);
        }
        var mesh = BrepTessellator.TessellateAll(restored, new BrepTessellationOptions(.005));
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        var nativeMesh = native["closed-cylinder-mesh"];
        await Assert.That(measured.Euler).IsEqualTo((int)nativeMesh[4]);
        await Assert.That(measured.InvalidEdges).IsEqualTo((int)nativeMesh[3]);
        await Assert.That(measured.OpenEdges).IsEqualTo((int)nativeMesh[2]);
        await Assert.That(measured.Area).IsEqualTo(nativeMesh[5]).Within(.05);
        await Assert.That(measured.Volume).IsEqualTo(nativeMesh[6]).Within(.05);
        await Assert.That(measured.Volume).IsEqualTo(measures.Volume).Within(.05);
        await Assert.That(measured.Area).IsEqualTo(measures.SurfaceArea).Within(.1);
    }

    [Test]
    [Arguments(168, "folded-wall")]
    [Arguments(195, "folded-wall-cap")]
    public async Task Should_remove_folded_walls_and_point_sized_bounds_before_closing_the_box(int id, string key)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_folded_walls.stp")), 200);
        var record = reader.ReadSolid((ulong)id);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Assert.That(record.Faces.Length).IsEqualTo(6);
        await Assert.That(record.Faces.All(face => face.Plane is not null && face.Loops.Length == 1)).IsTrue();
        await Assert.That(record.Loops.All(loop => loop.Trims.Length == 4)).IsTrue();
        await Assert.That(record.Vertices.Length).IsEqualTo(8);
        await Assert.That(record.Edges.Length).IsEqualTo(12);
        await Assert.That(record.Edges.All(edge => edge.Curve is SegmentRecord)).IsTrue();

        var native = await SolidCoreReference.ReadObservations("step_solid", "TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE");
        var rust = native[key];
        await CheckIncidenceCounts(record, rust);
        var measures = BrepOperations.Measure(record, 1e-7);
        foreach (var (area, volume) in new[] { (2200d, 6000d), (rust[5], rust[6]) })
        {
            await GeometryAssert.Close(measures.SurfaceArea, area, "recovered box area");
            await GeometryAssert.Close(measures.Volume, volume, "recovered box volume");
        }

        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.005)));
        var rustMesh = native[$"{key}-mesh"];
        await Assert.That(mesh.OpenEdges).IsEqualTo((int)rustMesh[2]);
        await Assert.That(mesh.InvalidEdges).IsEqualTo((int)rustMesh[3]);
        await Assert.That(mesh.Euler).IsEqualTo((int)rustMesh[4]);
        await GeometryAssert.Close(mesh.Area, rustMesh[5], "welded box area");
        await GeometryAssert.Close(mesh.Volume, rustMesh[6], "welded box volume");
    }

    [Test]
    public async Task Should_remove_a_folded_face_before_trying_to_infer_its_plane()
    {
        var source = Source("step_folded_walls.stp");
        var expected = new StepGeometryReader(StepPart21.Parse(source), 200).ReadSolid(195);
        var implicitWall = source.Replace("#193=ADVANCED_FACE('',(#190),#192,.T.);",
            "#193=FACE('',(#190));", StringComparison.Ordinal);
        var record = new StepGeometryReader(StepPart21.Parse(implicitWall), 200).ReadSolid(195);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(JsonSerializer.Serialize(expected));
    }

    [Test]
    [Arguments(196, "folded-wall-wide", .006, 3)]
    [Arguments(197, "folded-wall-distinct", .002, 4)]
    public async Task Should_keep_walls_with_wider_ends_or_distinct_sides(int id, string key, double radius, int edges)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_folded_walls.stp")), 200);
        var record = reader.ReadShell((ulong)id);
        await Assert.That(record.Faces.Single().SurfaceLabel).IsTypeOf<CylinderSurfaceRecord>();
        await Assert.That(record.Edges.Length).IsEqualTo(edges);
        var native = await SolidCoreReference.ReadObservations("step_solid", "TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE");
        await CheckIncidenceCounts(record, native[key]);
        foreach (var trim in record.Loops.Single().Trims.Where(trim => record.Edges[trim.Edge!.Value].CurveLabel is CircleRecord))
        {
            var curve = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
            var sweep = curve.Evaluate(curve.DomainEnd).X - curve.Evaluate(curve.DomainStart).X;
            await Assert.That(Math.Abs(sweep)).IsEqualTo(4d).Within(1e-8);
        }
        var measured = BrepOperations.Measure(record, 1e-7);
        await Assert.That(measured.SurfaceArea).IsEqualTo(radius * Math.Tau * 30).Within(1e-6);
        await Assert.That(measured.SurfaceArea).IsEqualTo(native[key][5]).Within(1e-6);
        await Assert.That(measured.Volume).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_merge_twelve_pairs_of_twin_edges_into_a_closed_box()
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_twin_edges.stp")));
        var record = reader.ReadSolid(239);
        await Assert.That(reader.ReadEdge(87).IsReversed).IsTrue();
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        var edgeUses = record.Loops.SelectMany(loop => loop.Trims).GroupBy(trim => trim.Edge).ToArray();
        await Assert.That(edgeUses.Length).IsEqualTo(12);
        foreach (var edge in edgeUses)
        {
            await Assert.That(edge.Count()).IsEqualTo(2);
            await Assert.That(edge.Count(trim => trim.IsReversed)).IsEqualTo(1);
        }

        var native = await SolidCoreReference.ReadObservations("step_solid", "TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE");
        var rust = native["twin-box"];
        await CheckIncidenceCounts(record, rust);
        var measures = BrepOperations.Measure(record, 1e-7);
        foreach (var (area, volume) in new[] { (6d, 1d), (rust[5], rust[6]) })
        {
            await GeometryAssert.Close(measures.SurfaceArea, area, "unit box area");
            await GeometryAssert.Close(measures.Volume, volume, "unit box volume");
        }
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.005)));
        var rustMesh = native["twin-box-mesh"];
        await Assert.That(mesh.OpenEdges).IsEqualTo((int)rustMesh[2]);
        await Assert.That(mesh.InvalidEdges).IsEqualTo((int)rustMesh[3]);
        await Assert.That(mesh.Euler).IsEqualTo((int)rustMesh[4]);
        await GeometryAssert.Close(mesh.Area, rustMesh[5], "welded unit box area");
        await GeometryAssert.Close(mesh.Volume, rustMesh[6], "welded unit box volume");
    }

    [Test]
    [Arguments(240, "twin-distinct", 24)]
    [Arguments(243, "twin-ambiguous", 20)]
    public async Task Should_preserve_distinct_line_forms_and_ambiguous_endpoint_groups(int id, string key, int remaining)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_twin_edges.stp")));
        var record = reader.ReadShell((ulong)id);
        var native = await SolidCoreReference.ReadObservations("step_solid", "TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE");
        await CheckIncidenceCounts(record, native[key]);
        await Assert.That(record.Edges.Length).IsEqualTo(remaining);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsFalse();
        Action invalidSolid = () => reader.ReadSolid(242);
        await Assert.That(invalidSolid).Throws<StepGeometryException>().WithMessageMatching("*missing its opposite use*");
    }

    private static async Task CheckIncidenceCounts(BrepRecord record, double[] native)
    {
        double[] counts = [record.Vertices.Length, record.Edges.Length, record.Faces.Length, record.Shells.Length, record.Regions.Length];
        await Assert.That(counts.SequenceEqual(native[..5])).IsTrue();
    }

    [Test]
    public async Task Should_remove_the_reverse_run_on_a_spline_edge_shared_by_two_faces()
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_backtracking.stp")), 121);
        var authored = (BSplineCurve)reader.ReadCurve(28);
        var edge = reader.ReadEdge(29);
        await Assert.That(authored.ControlPoints[1].Y).IsEqualTo(-.001);
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(0, 1));
        var repaired = (BSplineCurve)edge.Curve;
        await Assert.That(repaired.EvaluateWithDerivative(0).Derivative.Y).IsGreaterThan(0);
        await Assert.That(repaired.ControlPoints[1].Z).IsEqualTo(30 + 1e-9).Within(1e-12);

        var record = reader.ReadSolid(118);
        var json = JsonSerializer.Serialize(record);
        var kernel = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(kernel.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(kernel))).IsEqualTo(json);
        var edgeIndex = record.Edges.Select((item, index) => (item, index)).Single(pair => pair.item.Curve is SplineCurveRecord).index;
        var uses = record.Faces.SelectMany(face => face.Loops.SelectMany(loop => record.Loops[loop].Trims)
            .Where(trim => trim.Edge == edgeIndex).Select(trim => (Face: face, Trim: trim))).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(uses[0].Trim.IsReversed).IsNotEqualTo(uses[1].Trim.IsReversed);
        foreach (var use in uses)
        {
            var plane = SurfaceConverter.ToKernel(use.Face.Plane!);
            var trim = UvCurveConverter.ToKernel((UvCurveRecord)use.Trim.ParameterCurve);
            foreach (var t in new[] { 0d, 1e-6, 1e-4, .5, 1 })
            {
                var uv = trim.Evaluate(t);
                await Assert.That(plane.Evaluate(uv.X, uv.Y).OffsetFrom(repaired.Evaluate(t)).Length).IsLessThan(1e-8);
            }
            var first = trim.Evaluate(0);
            var next = trim.Evaluate(1e-6);
            await Assert.That(plane.Evaluate(next.X, next.Y).Y).IsGreaterThan(plane.Evaluate(first.X, first.Y).Y);
        }

        var native = await SolidCoreReference.ReadObservations("step_solid", "TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE");
        var controls = native["backtracking-controls"];
        await Assert.That(controls.Length).IsEqualTo(repaired.ControlPoints.Length * 3);
        for (var i = 0; i < repaired.ControlPoints.Length; i++)
        {
            var point = new Point3d(controls[3 * i], controls[3 * i + 1], controls[3 * i + 2]);
            await Assert.That(repaired.ControlPoints[i].OffsetFrom(point).Length).IsLessThan(1e-12);
        }
        var rust = native["backtracking"];
        double[] counts = [record.Vertices.Length, record.Edges.Length, record.Faces.Length, record.Shells.Length, record.Regions.Length];
        await Assert.That(counts.SequenceEqual(rust[..5])).IsTrue();
        var measures = BrepOperations.Measure(record, 1e-7);
        foreach (var (area, volume) in new[] { (2200d, 6000d), (rust[5], rust[6]) })
        {
            await Assert.That(measures.SurfaceArea).IsEqualTo(area).Within(1e-6);
            await Assert.That(measures.Volume).IsEqualTo(volume).Within(1e-6);
        }
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.005)));
        var rustMesh = native["backtracking-mesh"];
        await Assert.That(mesh.OpenEdges).IsEqualTo((int)rustMesh[2]);
        await Assert.That(mesh.InvalidEdges).IsEqualTo((int)rustMesh[3]);
        await Assert.That(mesh.Euler).IsEqualTo((int)rustMesh[4]);
        await Assert.That(mesh.Area).IsEqualTo(rustMesh[5]).Within(1e-6);
        await Assert.That(mesh.Volume).IsEqualTo(rustMesh[6]).Within(1e-6);
    }

    [Test]
    public async Task Should_repair_an_interior_control_line_before_building_spline_face_trims()
    {
        const string key = "backtracking-sheet";
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_backtracking.stp")), 121);
        var authored = (BSplineSurface)reader.ReadSurface(137);
        var sheet = reader.ReadSplineFace(157);
        var face = sheet.Faces.Single();
        var repaired = (BSplineSurface)SurfaceConverter.ToKernel(face.Surface!);
        await Assert.That(authored.ControlPoints[7].X).IsEqualTo(3.9995);
        await Assert.That(repaired.ControlPoints[7]).IsEqualTo(new Point3d(4, 2.5, 40));
        await Assert.That(JsonSerializer.Serialize(sheet)).IsEqualTo(JsonSerializer.Serialize(reader.ReadSplineShell(158)));
        var reference = await SolidCoreReference.ReadObservations("step_solid", "TEDTOOLKIT_STEP_SOLID_SOLIDCORE_REFERENCE");
        var controls = reference[$"{key}-controls"];
        await Assert.That(controls.Length).IsEqualTo(repaired.ControlPoints.Length * 3);
        for (var i = 0; i < repaired.ControlPoints.Length; i++)
            await Assert.That(repaired.ControlPoints[i]).IsEqualTo(new Point3d(controls[3 * i], controls[3 * i + 1], controls[3 * i + 2]));
        var expected = reference[key];
        await Assert.That(sheet.Edges.Length).IsEqualTo((int)expected[1]);
        var measures = BrepOperations.Measure(sheet, 1e-7);
        await Assert.That(measures.SurfaceArea).IsEqualTo(50d).Within(1e-8);
        await Assert.That(measures.SurfaceArea).IsEqualTo(expected[5]).Within(1e-8);
        await Assert.That(measures.Volume).IsEqualTo(0d);

        var result = BrepTessellator.TessellateAll(sheet, new BrepTessellationOptions(.005));
        var mesh = HollowCylinderTests.MeasureMesh(result);
        var nativeMesh = reference[$"{key}-mesh"];
        await Assert.That(mesh.Euler).IsEqualTo((int)nativeMesh[4]);
        await Assert.That(mesh.InvalidEdges).IsEqualTo((int)nativeMesh[3]);
        await Assert.That(mesh.OpenEdges).IsEqualTo(result.EdgeVertices.Sum(samples => samples.Length - 1));
        await Assert.That(mesh.Area).IsEqualTo(nativeMesh[5]).Within(1e-8);
    }

    [Test]
    public async Task Should_share_topology_between_planar_and_rational_faces_in_an_open_shell()
    {
        const string placement = """
            #300=DIRECTION('',(0.,0.,1.));
            #301=DIRECTION('',(1.,0.,0.));
            #302=AXIS2_PLACEMENT_3D('',#1,#300,#301);
            #303=PLANE('',#302);
            #304=ORIENTED_OPEN_SHELL('',*,#87,.F.);
            """;
        var source = Source("step_spline_shell.stp")
            .Replace("#85=ADVANCED_FACE('',(#83),#20,.T.);", $"{placement}\n#85=ADVANCED_FACE('',(#83),#303,.T.);",
                StringComparison.Ordinal);
        var reader = new StepGeometryReader(StepPart21.Parse(source), 27);
        var record = reader.ReadShell(87);
        await Assert.That(record.Vertices.Length).IsEqualTo(6);
        await Assert.That(record.Edges.Length).IsEqualTo(7);
        await Assert.That(record.Faces[0].Plane).IsNotNull();
        await Assert.That(record.Faces[1].Surface).IsNotNull();
        var first = record.Loops[record.Faces[0].Loops[0]].Trims.Select(use => use.Edge);
        var second = record.Loops[record.Faces[1].Loops[0]].Trims.Select(use => use.Edge);
        await Assert.That(first.Intersect(second).Count()).IsEqualTo(1);
        await Assert.That(BrepOperations.Measure(record, 1e-7).SurfaceArea).IsEqualTo(1 + Math.Sqrt(1.25)).Within(1e-6);
        var reversed = reader.ReadShell(304);
        var expected = record.Shells[0].Faces.Select(use => use with { IsReversed = !use.IsReversed });
        await Assert.That(reversed.Shells[0].Faces.SequenceEqual(expected)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(reversed.Loops)).IsEqualTo(JsonSerializer.Serialize(record.Loops));
    }

    [Test]
    public async Task Should_restore_consistent_shell_sides_and_refuse_a_missing_face()
    {
        var source = Source("closed-spline-cylinder.step");
        var adjusted = source.Replace("#81 = CLOSED_SHELL('',(#61,#66,#73,#80));",
            "#90=ORIENTED_FACE('',*,#73,.F.);\n#81 = CLOSED_SHELL('',(#61,#66,#90,#80));", StringComparison.Ordinal);
        var baseline = CylinderReader(source).ReadShell(81);
        var reoriented = CylinderReader(adjusted).ReadShell(81);
        await Assert.That(JsonSerializer.Serialize(reoriented)).IsEqualTo(JsonSerializer.Serialize(baseline));
        var incomplete = source.Replace("(#61,#66,#73,#80)", "(#61,#66,#73)", StringComparison.Ordinal);
        Action read = () => CylinderReader(incomplete).ReadSolid(82);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*missing its opposite use*");
    }

    private static StepGeometryReader CylinderReader(string source) => new(StepPart21.Parse(source), 5);

    private static string Source(string name) => File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", name));
}
