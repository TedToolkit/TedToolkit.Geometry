using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSliverImportTests
{
    private const double SliverUncertainty = 1e-6;

    [Test]
    [Arguments(0.00000001, true, false)]
    [Arguments(0.0000001, true, false)]
    [Arguments(0.0000001, true, true)]
    public async Task Should_collapse_a_refused_narrow_face_and_rejoin_the_closed_shell(
        double width, bool misalignedStripPlane, bool variableSpeed)
    {
        var (file, strip) = BoxWithStrip(width, misalignedStripPlane, variableSpeed);
        var result = StepGeometryReader.ReadSolids(file);
        await AssertRepairedBox(result, strip);
        var record = result.Bodies.Single().Record;
        foreach (var vertex in record.Vertices)
        {
            // The pinned STEP provider widens the two collapsed starts by the separation of each pair.
            var expected = vertex.Point is { Y: 0, Z: 0 } ? SliverUncertainty + width : SliverUncertainty;
            await Assert.That(vertex.Tolerance).IsEqualTo(expected).Within(1e-14);
        }
        await Assert.That(record.Edges.All(edge => edge.Tolerance == SliverUncertainty)).IsTrue();
    }

    [Test]
    public async Task Should_refuse_a_closed_step_line_before_trying_to_collapse_the_sliver()
    {
        var (file, _) = BoxWithStrip(0, misalignedStripPlane: false);
        var result = StepGeometryReader.ReadSolids(file);
        await Assert.That(result.Bodies.IsEmpty).IsTrue();
        await Assert.That(result.Failures.Single().Message).Contains("closed edge on a line");

        var solid = file.Entities.Values.Single(entity => entity.Name == "MANIFOLD_SOLID_BREP");
        Action read = () => new StepGeometryReader(file).ReadSolid(solid.Id);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*closed edge on a line*");
    }

    [Test]
    public async Task Should_remove_a_folded_wall_with_authored_degenerate_spline_ends()
    {
        var (file, strip) = BoxWithStrip(0, misalignedStripPlane: false, useConstantSplinesForCoincidentEnds: true);
        var result = StepGeometryReader.ReadSolids(file);
        await AssertRepairedBox(result, strip, expectRefusedFace: false);
        await Assert.That(result.Bodies.Single().Notes[0]).IsEqualTo(
            "1 walls no wider than 0.000001 mm left out (an outline running out and back along itself)");
    }

    [Test]
    public async Task Should_keep_the_first_long_curve_when_the_refused_sliver_loop_is_rotated()
    {
        const double width = 1e-7;
        var (file, strip) = BoxWithStrip(width, misalignedStripPlane: true, variableSpeed: true,
            startStripAtRaisedSide: true);
        var result = StepGeometryReader.ReadSolids(file);
        await AssertRepairedBox(result, strip);
        var record = result.Bodies.Single().Record;
        var joined = record.Edges.Single(edge => record.Vertices[edge.StartVertex!.Value].Point is { Y: 0, Z: 0 } &&
            record.Vertices[edge.EndVertex!.Value].Point is { Y: 0, Z: 0 });
        await Assert.That(joined.Tolerance).IsEqualTo(SliverUncertainty);
        // The pinned provider retains the shifted quadratic and its variable-speed clock.
        await Assert.That(joined.Curve is SplineCurveRecord { Degree: 2 }).IsTrue();
        var curve = (SplineCurveRecord)joined.Curve;
        await Assert.That(curve.Controls.SequenceEqual(new Coordinate3[] { new(0, 0, width), new(1, 0, width), new(10, 0, width) }))
            .IsTrue();
        await Assert.That((joined.Start, joined.End)).IsEqualTo((0d, 1d));
    }

    [Test]
    [Arguments(0.0000001, true)]
    [Arguments(0.00001, false)]
    public async Task Should_collapse_a_point_face_only_when_all_its_vertices_can_merge(double spacing, bool recoverable)
    {
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        var (file, dot) = WriteBox([.. BoxCorners, new(spacing, 0, 0), new(2 * spacing, 0, 0)],
        [
            ([0, 2, 3, 1, 9], y, z.Scale(-1)), ([4, 5, 7, 6], x, z),
            ([0, 8, 9, 1, 5, 4], x, y.Scale(-1)), ([2, 6, 7, 3], z, y),
            ([0, 4, 6, 2], z, x.Scale(-1)), ([1, 3, 7, 5], y, x),
            ([0, 9, 8], y, z.Scale(-1)),
        ]);
        var result = StepGeometryReader.ReadSolids(file);
        if (recoverable)
        {
            await AssertRepairedBox(result, dot);
            return;
        }
        await Assert.That(result.Bodies.IsEmpty).IsTrue();
        await Assert.That(result.Failures.Single().Message).Contains($"#{dot}");
        await Assert.That(result.Failures.Single().Message).Contains("two-dimensional extent");
    }

    [Test]
    [Arguments(0.0000001, true)]
    [Arguments(0.00001, false)]
    public async Task Should_sew_both_pairs_of_a_zero_area_l_shaped_sliver(double spacing, bool recoverable)
    {
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        var (file, sliver) = WriteBox([.. BoxCorners, new(spacing, 0, 0), new(10, 20 - spacing, 0)],
        [
            ([0, 2, 3, 1], y, z.Scale(-1)), ([4, 5, 7, 6], x, z),
            ([0, 8, 1, 5, 4], x, y.Scale(-1)), ([2, 6, 7, 3], z, y),
            ([0, 4, 6, 2], z, x.Scale(-1)), ([1, 9, 3, 7, 5], y, x),
            ([0, 1, 3, 9, 1, 8], y, z.Scale(-1)),
        ]);
        var result = StepGeometryReader.ReadSolids(file);
        if (recoverable)
        {
            await AssertRepairedBox(result, sliver);
            return;
        }
        await Assert.That(result.Bodies.IsEmpty).IsTrue();
        await Assert.That(result.Failures.Single().Message).Contains($"#{sliver}");
        await Assert.That(result.Failures.Single().Message).Contains("encloses no UV area");
    }

    [Test]
    [Arguments(0.0000001, false, 7)]
    [Arguments(0.0000001, true, 6)]
    [Arguments(0.00001, true, 0)]
    public async Task Should_read_two_slivers_in_one_shell_with_all_repairs_applied_or_the_original_error(
        double topWidth, bool misalignedTopPlane, int expectedFaces)
    {
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        var (file, top) = WriteBox(
            [.. BoxCorners, new(0, 0, 0), new(10, 0, 0), new(0, 20, 30 - topWidth), new(10, 20, 30 - topWidth)],
        [
            ([0, 2, 3, 1], y, z.Scale(-1)), ([4, 5, 7, 6], x, z),
            ([8, 9, 5, 4], x, y.Scale(-1)), ([2, 10, 11, 3], z, y),
            ([8, 4, 6, 10, 2, 0], z, x.Scale(-1)), ([1, 3, 11, 7, 5, 9], y, x),
            ([0, 1, 9, 8], x, y.Scale(-1)), ([11, 10, 6, 7], x, misalignedTopPlane ? z : y),
        ], useConstantSplinesForCoincidentEnds: true);
        var bottom = file.Entities.Values.Where(entity => entity.Name == "ADVANCED_FACE").Select(entity => entity.Id).Order().ToArray()[^2];
        var result = StepGeometryReader.ReadSolids(file);
        if (expectedFaces == 0)
        {
            await Assert.That(result.Bodies.IsEmpty).IsTrue();
            var failure = result.Failures.Single().Message;
            await Assert.That(failure).Contains($"#{top}");
            await Assert.That(failure).Contains("two-dimensional extent");
            return;
        }

        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var body = result.Bodies.Single();
        body.Record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.FindTopologyIssues().IsEmpty).IsTrue();
        await Assert.That(body.Record.Faces.Length).IsEqualTo(expectedFaces);
        await Assert.That(body.FaceOrigins.Contains(bottom)).IsFalse();
        await Assert.That(body.FaceOrigins.Contains(top)).IsEqualTo(expectedFaces == 7);
        // The bottom is removed as a folded wall. A refused top needs the later sliver collapse.
        await Assert.That(body.Notes.Count(note => note.Contains("refused STEP face", StringComparison.Ordinal))).IsEqualTo(7 - expectedFaces);
        var foldedWall = body.Notes.Single(note => note.Contains("walls no wider than", StringComparison.Ordinal));
        var expectedWorking = expectedFaces == 7 ? "0.0000001" : "0.000001";
        await Assert.That(foldedWall).IsEqualTo($"1 walls no wider than {expectedWorking} mm left out (an outline running out and back along itself)");
        await Assert.That(BrepOperations.Measure(body.Record).Volume).IsEqualTo(6000).Within(1e-3);
    }

    [Test]
    public async Task Should_certify_the_outward_and_cavity_sides_independently_after_repair()
    {
        var (file, strip) = BoxWithStrip(1e-7, misalignedStripPlane: true, includeCavity: true);
        var result = StepGeometryReader.ReadSolids(file);
        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var body = result.Bodies.Single();
        body.Record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.FaceOrigins.Contains(strip)).IsFalse();
        await Assert.That(body.Record.Shells.Length).IsEqualTo(2);
        await Assert.That(body.Record.Regions.Count(region => region.IsVoid)).IsEqualTo(1);
        var kernel = BrepConverter.ToKernel(body.Record);
        await Assert.That(kernel.TryGetVolumeEnclosure(out var volume)).IsTrue();
        await Assert.That(volume.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(volume.Lower).IsLessThanOrEqualTo(5992);
        await Assert.That(volume.Upper).IsGreaterThanOrEqualTo(5992);
        await Assert.That(BrepOperations.Measure(body.Record).Volume).IsEqualTo(5992).Within(1e-3);

        var direct = new StepGeometryReader(file, body.RepresentationContextId!.Value).ReadSolid(body.EntityId);
        direct.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(direct.Faces.Length).IsEqualTo(body.Record.Faces.Length);
        await Assert.That(direct.Shells.Length).IsEqualTo(body.Record.Shells.Length);
        await Assert.That(BrepOperations.Measure(direct).Volume).IsEqualTo(5992).Within(1e-3);
    }

    private static async Task AssertRepairedBox(StepBodyImport result, ulong removedFace, bool expectRefusedFace = true)
    {
        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var body = result.Bodies.Single();
        body.Record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.FindTopologyIssues().IsEmpty).IsTrue();
        await Assert.That(body.FaceOrigins.Contains(removedFace)).IsFalse();
        await Assert.That(body.Notes.Any(note => note.Contains($"refused STEP face #{removedFace}", StringComparison.Ordinal)))
            .IsEqualTo(expectRefusedFace);
        await Assert.That(body.Record.Faces.Length).IsEqualTo(6);
        await Assert.That(body.Record.Edges.Length).IsEqualTo(12);
        await Assert.That(body.Record.Vertices.Length).IsEqualTo(8);
        await Assert.That(BrepOperations.Measure(body.Record).Volume).IsEqualTo(6000).Within(1e-3);
    }

    [Test]
    [Arguments(0.0000001)]
    [Arguments(0.00001)]
    public async Task Should_keep_a_narrow_face_whose_chart_can_be_read(double width)
    {
        var (file, strip) = BoxWithStrip(width, misalignedStripPlane: false);
        var result = StepGeometryReader.ReadSolids(file);
        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var body = result.Bodies.Single();
        await Assert.That(body.FaceOrigins.Contains(strip)).IsTrue();
        await Assert.That(body.Notes.Any(note => note.Contains("refused STEP face", StringComparison.Ordinal))).IsFalse();
        await Assert.That(body.Record.Faces.Length).IsEqualTo(7);
        await Assert.That(body.Record.Edges.Length).IsEqualTo(15);
        await Assert.That(body.Record.Vertices.Length).IsEqualTo(10);
    }

    [Test]
    public async Task Should_keep_the_original_diagnostic_when_the_refused_face_is_too_wide()
    {
        var (file, strip) = BoxWithStrip(0.00001, misalignedStripPlane: true);
        var result = StepGeometryReader.ReadSolids(file);
        await Assert.That(result.Bodies.IsEmpty).IsTrue();
        await Assert.That(result.Failures.Single().Message).Contains($"#{strip}");
        await Assert.That(result.Failures.Single().Message).Contains("two-dimensional extent");
    }

    // Assembly topology mirrors box_with_sliver in the pinned SolidCore assembly tests.
    private static (StepExchange File, ulong StripId) BoxWithStrip(double width, bool misalignedStripPlane,
        bool variableSpeed = false, bool includeCavity = false, bool startStripAtRaisedSide = false,
        bool useConstantSplinesForCoincidentEnds = false)
    {
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        return WriteBox([.. BoxCorners, new(0, 0, width), new(10, 0, width)],
        [
            ([0, 2, 3, 1], y, z.Scale(-1)), ([4, 5, 7, 6], x, z),
            ([8, 9, 5, 4], x, y.Scale(-1)), ([2, 6, 7, 3], z, y),
            ([8, 4, 6, 2, 0], z, x.Scale(-1)), ([1, 3, 7, 5, 9], y, x),
            ([0, 1, 9, 8], x, misalignedStripPlane ? z : y.Scale(-1)),
        ], variableSpeed, includeCavity, startStripAtRaisedSide, useConstantSplinesForCoincidentEnds);
    }

    private static readonly Point3d[] BoxCorners =
    [
        new(0, 0, 0), new(10, 0, 0), new(0, 20, 0), new(10, 20, 0),
        new(0, 0, 30), new(10, 0, 30), new(0, 20, 30), new(10, 20, 30),
    ];

    private static (StepExchange File, ulong LastFace) WriteBox(Point3d[] points,
        (int[] Corners, Vector3d U, Vector3d Normal)[] faces, bool variableSpeed = false, bool includeCavity = false,
        bool startStripAtRaisedSide = false, bool useConstantSplinesForCoincidentEnds = false)
    {
        var entities = new List<string>();
        var innerStart = points.Length;
        if (includeCavity)
            points = [.. points, .. BoxCorners.Select(point =>
                new Point3d(point.X == 0 ? 1 : 3, point.Y == 0 ? 1 : 3, point.Z == 0 ? 1 : 3))];
        var pointIds = points.Select(point => Add(FormattableString.Invariant($"CARTESIAN_POINT('',({point.X:R},{point.Y:R},{point.Z:R}))"))).ToArray();
        var vertexIds = pointIds.Select(point => Add($"VERTEX_POINT('',#{point})")).ToArray();
        var edges = new Dictionary<(int First, int Last), ulong>();
        var faceIds = faces.Select((face, index) => Face(face.Corners, face.U, face.Normal,
            startStripAtRaisedSide && index == faces.Length - 1)).ToArray();
        var shell = Add($"CLOSED_SHELL('',({References(faceIds)}))");
        var body = includeCavity
            ? Add($"BREP_WITH_VOIDS('Box with an extra face and a cavity',#{shell},(#{Cavity()}))")
            : Add($"MANIFOLD_SOLID_BREP('Box with an extra face',#{shell})");
        var unit = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        var uncertainty = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.000001),#{unit},'distance_accuracy_value','')");
        var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{uncertainty}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{unit}))REPRESENTATION_CONTEXT('mm',''))");
        Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{body}),#{context})");
        var file = StepPart21.Parse($"""
            ISO-10303-21;
            HEADER;
            FILE_DESCRIPTION(('Sliver regression'),'2;1');
            FILE_NAME('strip.stp','',(),(),'','','');
            FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
            ENDSEC;
            DATA;
            {string.Join(Environment.NewLine, entities)}
            ENDSEC;
            END-ISO-10303-21;
            """);
        return (file, faceIds[^1]);

        ulong Add(string entity)
        {
            var id = (ulong)entities.Count + 1;
            entities.Add($"#{id}={entity};");
            return id;
        }

        ulong Direction(Vector3d direction) => Add(FormattableString.Invariant(
            $"DIRECTION('',({direction.X:R},{direction.Y:R},{direction.Z:R}))"));

        ulong EdgeUse(int from, int to)
        {
            var (first, last) = (Math.Min(from, to), Math.Max(from, to));
            if (!edges.TryGetValue((first, last), out var edge))
            {
                var curve = EdgeGeometry(first, last);
                edge = Add($"EDGE_CURVE('',#{vertexIds[first]},#{vertexIds[last]},#{curve},.T.)");
                edges.Add((first, last), edge);
            }
            return Add($"ORIENTED_EDGE('',*,*,#{edge},{(from == first ? ".T." : ".F.")})");
        }

        ulong EdgeGeometry(int first, int last)
        {
            if (useConstantSplinesForCoincidentEnds && points[first] == points[last])
                return Add($"B_SPLINE_CURVE_WITH_KNOTS('',1,(#{pointIds[first]},#{pointIds[last]}),.UNSPECIFIED.,.T.,.F.,(2,2),(0.,1.),.UNSPECIFIED.)");
            if (variableSpeed && (first, last) == (8, 9))
            {
                var middle = Add(FormattableString.Invariant($"CARTESIAN_POINT('',(1.,0.,{points[first].Z:R}))"));
                return Add($"B_SPLINE_CURVE_WITH_KNOTS('',2,(#{pointIds[first]},#{middle},#{pointIds[last]}),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.)");
            }
            var direction = points[last] == points[first] ? new Vector3d(0, 0, 1) : points[last].OffsetFrom(points[first]);
            var vector = Add($"VECTOR('',#{Direction(direction)},1.)");
            return Add($"LINE('',#{pointIds[first]},#{vector})");
        }

        ulong Face(int[] corners, Vector3d u, Vector3d normal, bool rotateBound = false)
        {
            var uses = corners.Select((corner, i) => EdgeUse(corner, corners[(i + 1) % corners.Length])).ToArray();
            if (rotateBound)
                uses = [.. uses.Skip(2), .. uses.Take(2)];
            var loop = Add($"EDGE_LOOP('',({References(uses)}))");
            var bound = Add($"FACE_OUTER_BOUND('',#{loop},.T.)");
            var placement = Add($"AXIS2_PLACEMENT_3D('',#{pointIds[corners[0]]},#{Direction(normal)},#{Direction(u)})");
            var plane = Add($"PLANE('',#{placement})");
            return Add($"ADVANCED_FACE('',(#{bound}),#{plane},.T.)");
        }

        ulong Cavity()
        {
            var x = new Vector3d(1, 0, 0);
            var y = new Vector3d(0, 1, 0);
            var z = new Vector3d(0, 0, 1);
            ulong[] innerFaces =
            [
                InnerFace([0, 2, 3, 1], y, z.Scale(-1)), InnerFace([4, 5, 7, 6], x, z),
                InnerFace([0, 1, 5, 4], x, y.Scale(-1)), InnerFace([2, 6, 7, 3], z, y),
                InnerFace([0, 4, 6, 2], z, x.Scale(-1)), InnerFace([1, 3, 7, 5], y, x),
            ];
            var innerShell = Add($"CLOSED_SHELL('',({References(innerFaces)}))");
            return Add($"ORIENTED_CLOSED_SHELL('',*,#{innerShell},.T.)");

            ulong InnerFace(int[] corners, Vector3d u, Vector3d normal) =>
                Face(corners.Select(corner => corner + innerStart).ToArray(), u, normal);
        }

        static string References(IEnumerable<ulong> ids) => string.Join(",", ids.Select(id => $"#{id}"));
    }
}
