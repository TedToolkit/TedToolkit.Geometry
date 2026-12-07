using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed partial class StepInstanceReaderTests
{
    [Test]
    public async Task Should_preserve_replica_parameters_and_map_points_and_derivatives()
    {
        var reader = Reader();
        var imperial = Reader(120);
        var rust = await ReadRust();
        for (var id = 21UL; id <= 24; id++)
        {
            var transform = reader.ReadTransformation(id);
            if (id == 23)
            {
                // The legacy capture used the old omitted-axis rules for operator #23.
                await AssertTiltedReplicaTransform(transform);
            }
            else
            {
                var key = $"transform-{id}";
                await Compare([.. Coordinates(transform.Origin), .. Coordinates(transform.XAxis),
                    .. Coordinates(transform.YAxis), .. Coordinates(transform.ZAxis)], rust[key], key);
            }
        }

        for (var id = 30UL; id <= 35; id++)
        {
            var replica = (StepCurveReplica)(id == 34 ? imperial : reader).ReadCurve(id);
            await Assert.That(replica.DomainStart).IsEqualTo(replica.Parent.DomainStart);
            await Assert.That(replica.DomainEnd).IsEqualTo(replica.Parent.DomainEnd);
            if (id == 33)
            {
                // The nested curve depends on operator #23, so use the pinned basis in the closed form.
                await AssertTiltedReplicaPoints(replica);
            }
            else
            {
                var key = $"curve-{id}";
                await CompareReplicaPoints(replica, rust[key], key);
            }
        }
    }

    /// <summary>Reads the same scaled circle replica when the operator has one or three leading labels.</summary>
    [Test]
    [Arguments("''")]
    [Arguments("'representation','operator','description'")]
    public async Task Should_preserve_the_replica_transform_with_alternate_operator_labels(string labels)
    {
        var reader = await ReaderWithOperatorLabels(21, labels);
        var native = await ReadRust();
        var transform = reader.ReadTransformation(21);

        // The archive measures the equivalent two-label operator and circle.
        await Compare([.. Coordinates(transform.Origin), .. Coordinates(transform.XAxis),
            .. Coordinates(transform.YAxis), .. Coordinates(transform.ZAxis)], native["transform-21"], "transform-21");
        await CompareReplicaPoints(reader.ReadCurve(30), native["curve-30"], "curve-30");
    }

    /// <summary>Decodes a one-label operator with omitted axes and scale in the inch context.</summary>
    [Test]
    public async Task Should_scale_the_replica_translation_when_the_operator_description_and_axes_are_omitted()
    {
        var reader = await ReaderWithOperatorLabels(24, "''", 120);
        await Assert.That(reader.ReadTransformation(24).Origin).IsEqualTo(new Point3d(25.4, 0, 0));
        await CompareReplicaPoints(reader.ReadCurve(34), (await ReadRust())["curve-34"], "curve-34");
    }

    /// <summary>Rejects the decoded zero scale at the operator referenced by a replica.</summary>
    [Test]
    public async Task Should_refuse_a_zero_replica_scale_when_the_operator_description_is_omitted()
    {
        var reader = await ReaderWithOperatorLabels(25, "''");
        var error = await Assert.That(() => reader.ReadCurve(37)).Throws<StepGeometryException>();
        await Assert.That(error?.EntityId).IsEqualTo(25UL);
        await Assert.That(error?.Message).IsEqualTo("STEP instance #25. The transformation scale must be positive.");
    }

    /// <summary>Uses global Y for the first axis when the authored third axis is parallel to global X.</summary>
    [Test]
    [Arguments(1)]
    [Arguments(-1)]
    public async Task Should_fall_back_to_global_y_when_the_third_axis_is_along_global_x(int sign)
    {
        var reader = await ReaderWithFixtureChange("#6=DIRECTION('',(0.,1.,1.));", $"#6=DIRECTION('',({sign}.,0.,0.));");
        var transform = reader.ReadTransformation(23);

        await Assert.That(transform.XAxis).IsEqualTo(new Vector3d(0, 1, 0));
        await Assert.That(transform.YAxis).IsEqualTo(new Vector3d(0, 0, sign));
        await Assert.That(transform.ZAxis).IsEqualTo(new Vector3d(sign, 0, 0));
    }

    /// <summary>Keeps the projected default second axis even when it reflects a replica and refuses that replica as an edge.</summary>
    [Test]
    public async Task Should_keep_the_default_second_axis_of_a_reflected_replica()
    {
        var reader = await ReaderWithFixtureChange("#22=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#6,#2,#20,0.5,#4);",
            "#9990=DIRECTION('',(-1.,0.,0.));\n#22=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#9990,$,#20,0.5,#4);");
        var transform = reader.ReadTransformation(22);
        await Assert.That(transform.XAxis).IsEqualTo(new Vector3d(-.5, 0, 0));
        await Assert.That(transform.YAxis).IsEqualTo(new Vector3d(0, .5, 0));

        var replica = reader.ReadCurve(32);
        await Compare(Coordinates(replica.Evaluate(Math.PI / 2)), [5, 5, 0], "reflected replica");
        await Assert.That(() => reader.ReadEdge(255)).Throws<NotSupportedException>()
            .WithMessageMatching("*#32 is a reflected replica used as an edge*");
    }

    /// <summary>Treats a derived replica scale as one while scaling the origin and parent geometry from inches.</summary>
    [Test]
    public async Task Should_use_unit_scale_when_the_replica_scale_is_derived()
    {
        var reader = await ReaderWithFixtureChange("#24=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',$,$,#9,$,$);",
            "#24=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',$,$,#9,*,$);", 120);

        await Assert.That(reader.ReadTransformation(24)).IsEqualTo(Transform3d.Identity.Translate(new(25.4, 0, 0)));
        // The archive uses the equivalent omitted scale in the unmodified inch fixture.
        await CompareReplicaPoints(reader.ReadCurve(34), (await ReadRust())["curve-34"], "curve-34");
    }

    [Test]
    public async Task Should_handle_knot_sides_and_seam_crossing_trims_of_a_replica()
    {
        var reader = Reader();
        var replica = reader.ReadCurve(35);
        var left = replica.EvaluateJet(1d, SplineKnotSide.Left);
        var right = replica.EvaluateJet(1d, SplineKnotSide.Right);
        await Assert.That(left.Position).IsEqualTo(new Point3d(5, .5, 0));
        await Assert.That(right.Position).IsEqualTo(left.Position);
        await Assert.That(left.FirstDerivative).IsEqualTo(new Vector3d(0, .5, 0));
        await Assert.That(right.FirstDerivative).IsEqualTo(new Vector3d(1, 0, 0));

        foreach (var (trim, scale) in new[] { (Reader(120).ReadCurve(40), 25.4), (reader.ReadCurve(43), 1d) })
        {
            await Compare([trim.DomainStart, trim.DomainEnd], [1.5 * Math.PI, 2.5 * Math.PI], "seam-crossing trim");
            await Compare(Coordinates(trim.Evaluate(Math.Tau)), [5 * scale, 20 * scale, 0], "trim sample");
            await Compare(Coordinates(trim.EvaluateJet(Math.Tau, SplineKnotSide.Right).FirstDerivative),
                [-20 * scale, 0, 0], "trim tangent");
        }
    }

    [Test]
    public async Task Should_bound_a_replica_line_by_its_vertices_and_share_the_edge_between_oriented_uses()
    {
        var reader = Reader();
        var edge = reader.ReadEdge(210);
        var forward = reader.ReadEdgeUse(213);
        var backward = reader.ReadEdgeUse(212);
        await Assert.That(ReferenceEquals(edge, forward.Edge)).IsTrue();
        await Assert.That(ReferenceEquals(edge, backward.Edge)).IsTrue();
        await Assert.That(edge.Curve).IsTypeOf<LineSegment3d>();
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(0, 1));
        await Assert.That(edge.IsReversed).IsTrue();
        await Assert.That(edge.HasSenseMismatch).IsTrue();
        await Assert.That(forward.Start.Id).IsEqualTo(204UL);
        await Assert.That(forward.End.Id).IsEqualTo(205UL);
        await Assert.That(backward.Start).IsEqualTo(forward.End);
        await Assert.That(backward.End).IsEqualTo(forward.Start);

        var rust = await ReadRust();
        await Compare(rust["edge-diagnostics"], [1, 1], "replica and plain support are equivalent and both report the sense mismatch");
        await CompareEdge(forward, rust["edge-210"], angular: false);
    }

    [Test]
    public async Task Should_unwrap_a_directed_replica_arc_and_keep_the_full_turn_when_closed()
    {
        var reader = Reader();
        var forward = reader.ReadEdgeUse(252);
        var backward = reader.ReadEdgeUse(253);
        await Assert.That(forward.Edge.Curve).IsTypeOf<Circle3d>();
        await Assert.That(backward.IsReversed).IsTrue();
        await Assert.That(backward.Start).IsEqualTo(forward.End);
        await Assert.That(backward.End).IsEqualTo(forward.Start);
        await Compare([forward.Edge.Interval.Min, forward.Edge.Interval.Max],
            [1.5 * Math.PI, 2.5 * Math.PI], "seam-crossing arc");
        await Assert.That(backward.Edge.Interval).IsEqualTo(forward.Edge.Interval);

        var closed = reader.ReadEdge(254);
        await Assert.That(closed.Start).IsEqualTo(closed.End);
        await GeometryAssert.Close(closed.Interval.Length, Math.Tau, "one-vertex period");
        await CompareEdge(forward, (await ReadRust())["edge-252"], angular: true);
    }

    [Test]
    public async Task Should_reject_recursive_uses_reflected_edges_and_invalid_edge_vertices()
    {
        var reader = Reader();
        Action cycle = () => reader.ReadEdgeUse(214);
        Action reflected = () => reader.ReadEdge(255);
        Action offCurve = () => reader.ReadEdge(256);
        Action closedLine = () => reader.ReadEdge(257);
        await Assert.That(cycle).Throws<StepGeometryException>();
        await Assert.That(reflected).Throws<NotSupportedException>();
        await Assert.That(offCurve).Throws<StepGeometryException>();
        await Assert.That(closedLine).Throws<StepGeometryException>();
    }

    [Test]
    public async Task Should_import_measure_and_mesh_the_planar_sheet_bound_by_a_replica_line()
    {
        var record = Reader().ReadPlanarFace(233);
        var restored = await CompareSheet(record, "face-233");
        var native = (await ReadRust())["face-233-mesh"];
        var mesh = BrepTessellator.TessellateAll(restored);
        await Assert.That(mesh.Vertices.Length).IsEqualTo((int)native[0]);
        await Assert.That(mesh.Triangles.Length).IsEqualTo((int)native[1]);
        await Assert.That(mesh.EdgeVertices.All(edge => edge.Length == 2)).IsTrue();
        var area = mesh.Triangles.Sum(triangle =>
        {
            var a = mesh.Vertices[triangle.A];
            var b = mesh.Vertices[triangle.B];
            var c = mesh.Vertices[triangle.C];
            return ((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X)) / 2;
        });
        await GeometryAssert.Close(area, native[5], "planar triangle area and winding");
    }

    [Test]
    public async Task Should_convert_a_replica_arc_and_its_planar_trim_to_the_same_spline_interval()
    {
        var record = Reader().ReadPlanarFace(263);
        var restored = await CompareSheet(record, "face-263");
        var edge = restored.Edges[0];
        await Assert.That(edge.Curve).IsTypeOf<HomogeneousSplineCurveRecord>();
        await Assert.That(edge.CurveLabel).IsTypeOf<CircleRecord>();
        await Assert.That(restored.Loops[0].Trims[0].ParameterCurve).IsTypeOf<HomogeneousSplineCurve2dRecord>();
        restored.ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    public async Task Should_keep_the_outer_bound_first_when_the_step_face_lists_its_hole_first()
    {
        var record = Reader().ReadPlanarFace(324);
        var restored = await CompareSheet(record, "face-324");
        var face = restored.Faces[0];
        await Assert.That(face.Loops.Length).IsEqualTo(2);
        await Assert.That(face.ModeledDomain).IsEqualTo(new FaceDomainRecord(1, 3, 5, 15));
        var outerEdge = restored.Edges[restored.Loops[face.Loops[0]].Trims[0].Edge!.Value];
        var innerEdge = restored.Edges[restored.Loops[face.Loops[1]].Trims[0].Edge!.Value];
        await Assert.That(restored.Vertices[outerEdge.StartVertex!.Value].Point).IsEqualTo(new Coordinate3(5, 3, 0));
        await Assert.That(restored.Vertices[innerEdge.StartVertex!.Value].Point).IsEqualTo(new Coordinate3(2, 5, 0));
    }

    [Test]
    public async Task Should_mesh_the_imported_half_disk_and_sheet_with_a_hole()
    {
        var reader = Reader();
        var native = await ReadRust();
        foreach (var id in new[] { 263UL, 324UL })
        {
            var record = reader.ReadPlanarFace(id);
            var mesh = BrepTessellator.TessellateAll(record, curvedEdgeSegments: 256);
            var measured = HollowCylinderTests.MeasureMesh(mesh);
            var key = $"face-{id}";
            var nativeMesh = native[$"{key}-mesh"];
            await Assert.That(measured.Euler).IsEqualTo((int)nativeMesh[4]).Because(key);
            await Assert.That(measured.InvalidEdges).IsEqualTo((int)nativeMesh[3]).Because(key);
            await Assert.That(measured.OpenEdges).IsEqualTo(mesh.EdgeVertices.Sum(edge => edge.Length - 1)).Because(key);
            if (id == 324)
                await GeometryAssert.Close(measured.Area, nativeMesh[5], key);
            else
            {
                // The Rust reference controls angular/chord error and this API controls samples per edge.
                var expectedArea = native[key][0];
                await Assert.That(measured.Area).IsLessThanOrEqualTo(expectedArea).Because(key);
                await Assert.That(measured.Area).IsEqualTo(expectedArea).Within(.05).Because(key);
                await Assert.That(measured.Area).IsEqualTo(nativeMesh[5]).Within(.1).Because(key);
            }
        }
    }

    [Test]
    public async Task Should_match_solidcore_adaptive_samples_on_the_step_half_disk()
    {
        var record = Reader().ReadPlanarFace(263);
        var native = await ReadRust();
        var cases = new[]
        {
            (Key: "adaptive-arc-chord", Options: new BrepTessellationOptions(.07)),
            (Key: "adaptive-arc-angle", Options: new BrepTessellationOptions(5, 22 * Math.PI / 180)),
        };
        foreach (var (key, options) in cases)
        {
            var mesh = BrepTessellator.TessellateAll(record, options);
            var points = mesh.EdgeVertices[0].Select(i => mesh.Vertices[i]).SelectMany(p => new[] { p.X, p.Y, p.Z }).ToArray();
            await Compare(points, native[key], key);
            await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue().Because(key);
            var measured = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That(measured.OpenEdges).IsEqualTo(mesh.EdgeVertices.Sum(edge => edge.Length - 1)).Because(key);
            await Assert.That(measured.InvalidEdges).IsEqualTo(0).Because(key);
        }
    }

    [Test]
    public async Task Should_compose_face_and_bound_orientations_and_reject_an_open_loop()
    {
        var reader = Reader();
        var forward = reader.ReadPlanarFace(233);
        var reversed = reader.ReadPlanarFace(267);
        await Assert.That(reversed.Faces[0].FirstSideIsReversed).IsTrue();
        await Assert.That(reversed.Shells[0].Faces[0].IsReversed).IsTrue();
        await Assert.That(JsonSerializer.Serialize(reversed.Loops)).IsEqualTo(JsonSerializer.Serialize(forward.Loops));
        Action openLoop = () => reader.ReadPlanarFace(270);
        Action nonPlanar = () => reader.ReadPlanarFace(271);
        await Assert.That(openLoop).Throws<StepGeometryException>();
        await Assert.That(nonPlanar).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_evaluate_and_round_trip_signed_toroidal_charts_and_the_branch_hint()
    {
        var reader = Reader();
        var rust = await ReadRust();
        foreach (var id in new[] { 50UL, 51UL, 52UL, 53UL, 54UL, 55UL, 58UL })
        {
            var surface = reader.ReadSurface(id);
            var record = SurfaceConverter.ToRecord(surface);
            var restored = SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(JsonSerializer.Serialize(record))!);
            var key = $"surface-{id}";
            var data = record switch
            {
                TorusSurfaceRecord ring => new[] { ring.MajorRadius, ring.MinorRadius, -1d },
                ToroidalSurfaceRecord torus => [torus.MajorRadius, torus.MinorRadius, torus.SelectOuter switch
                    {
                        true => 1d,
                        false => 0d,
                        null => -1d,
                    }],
                _ => throw new InvalidOperationException("Expected toroidal data."),
            };
            await Compare(data, rust[$"surface-data-{id}"], key);
            await Assert.That(restored.GetType()).IsEqualTo(surface.GetType());
            await Assert.That(SurfaceConverter.ToRecord(restored)).IsEqualTo(record).Because(key);
            var points = rust[key];
            for (var i = 0; i < points.Length; i += 5)
            {
                var u = points[i];
                var v = points[i + 1];
                await Compare(Coordinates(surface.Evaluate(u, v)), points.AsSpan(i + 2, 3).ToArray(), key);
                await Compare(Jet(restored, u, v), Jet(surface, u, v), $"portable {key}");
            }
            if (id == 55)
                continue;
        }

        await Compare(Coordinates(reader.ReadSurface(50).Evaluate(0, Math.PI)), [-1, 0, 0], "signed spindle radius");
        await Compare(Coordinates(reader.ReadSurface(51).EvaluateWithDerivatives(.2, Math.PI).DerivativeU),
            [0, 0, 0], "horn cusp");
        await Compare(Coordinates(reader.ReadSurface(52).Evaluate(0, Math.PI)), [-3, 0, 0], "negative major radius");
    }

    [Test]
    public async Task Should_use_two_angular_parameters_for_toroidal_pcurves_and_rectangles()
    {
        var reader = Reader(120);
        var rust = await ReadRust();
        var associated = (StepSurfaceCurve)reader.ReadCurve(86);
        var pcurve = (StepParameterCurve)associated.Associations.Single();
        var uv = pcurve.Evaluate(.5);
        await Compare([uv.X, uv.Y, .. Coordinates(pcurve.EvaluateOnSurface(.5))], rust["pcurve"], "toroidal chart");
        var rectangle = (StepRectangularTrimmedSurface)reader.ReadSurface(90);
        await Assert.That(ReferenceEquals(rectangle.Basis, pcurve.Surface)).IsTrue();
        await Compare([rectangle.FirstCorner.X, rectangle.FirstCorner.Y, rectangle.SecondCorner.X, rectangle.SecondCorner.Y],
            rust["rectangle"], "toroidal trim rectangle");
    }

    [Test]
    public async Task Should_compute_a_signed_torus_offset_using_the_parametric_normal()
    {
        var reader = Reader();
        var offset = reader.ReadSurface(59);
        await Compare(Jet(offset, 0, 0), [3.2, 0, 0, 0, 3.2, 0, 0, 0, 2.2], "outer spindle offset");
        await Compare(Jet(offset, 0, Math.PI), [-.8, 0, 0, 0, -.8, 0, 0, 0, -1.8], "inner spindle offset");
    }

    [Test]
    public async Task Should_reject_cycles_degenerate_axes_and_invalid_radii_or_selectors()
    {
        var reader = Reader();
        var failures = (await ReadRust())["errors"];
        ulong[] ids = [36, 37, 38, 39, 56, 57];
        for (var i = 0; i < ids.Length; i++)
        {
            var id = ids[i];
            Action read = id < 50 ? () => reader.ReadCurve(id) : () => reader.ReadSurface(id);
            if (id == 38)
                await Assert.That(read).Throws<NotSupportedException>();
            else
                await Assert.That(read).Throws<StepGeometryException>();
            await Assert.That(failures[i]).IsEqualTo(1d);
        }
    }

    private static double[] Jet(ISurface3d surface, double u, double v)
    {
        var (point, du, dv) = surface.EvaluateWithDerivatives(u, v);
        return [.. Coordinates(point), .. Coordinates(du), .. Coordinates(dv)];
    }

    private static async Task CompareEdge(StepEdgeUse use, double[] rust, bool angular)
    {
        await Assert.That(use.IsReversed).IsEqualTo(rust[0] == 0);
        var interval = use.Edge.Interval;
        for (var sample = 0; sample < 3; sample++)
        {
            var offset = 1 + sample * 7;
            var t = interval.Min + interval.Length * rust[offset];
            var jet = use.Edge.Curve.EvaluateJet(t, SplineKnotSide.Right);
            var point = Coordinates(jet.Position);
            var tangent = Coordinates(jet.FirstDerivative);
            await Compare(point, rust.AsSpan(offset + 1, 3).ToArray(), "SolidCore edge point");
            var solidCoreTangent = rust.AsSpan(offset + 4, 3).ToArray();
            if (angular)
                await Compare(Unit(tangent), Unit(solidCoreTangent), "SolidCore edge tangent direction");
            else
                await Compare(tangent, solidCoreTangent, "SolidCore line derivative");
        }
    }

    private static double[] Unit(double[] components)
    {
        var length = Math.Sqrt(components.Sum(component => component * component));
        return components.Select(component => component / length).ToArray();
    }

    private static async Task<BrepRecord> CompareSheet(BrepRecord record, string key)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var kernel = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        var restored = BrepConverter.ToRecord(kernel);
        await Assert.That(JsonSerializer.Serialize(restored)).IsEqualTo(json);
        const double relativeTolerance = 1e-7;
        var area = BrepOperations.Measure(restored, relativeTolerance).SurfaceArea;
        var solidCore = (await ReadRust())[key];
        await Compare([restored.Vertices.Length, restored.Edges.Length, restored.Faces.Length], solidCore[1..], key);
        await Assert.That(area).IsEqualTo(solidCore[0]).Within(relativeTolerance * solidCore[0]).Because(key);
        return restored;
    }

    private static Task AssertTiltedReplicaTransform(Transform3d transform)
    {
        var diagonal = Math.Sqrt(.5);
        return Compare([.. Coordinates(transform.Origin), .. Coordinates(transform.XAxis),
            .. Coordinates(transform.YAxis), .. Coordinates(transform.ZAxis)],
            [0, 0, 0, 1, 0, 0, 0, diagonal, -diagonal, 0, diagonal, diagonal], "tilted operator #23");
    }

    private static async Task AssertTiltedReplicaPoints(ICurve3d replica)
    {
        var diagonal = Math.Sqrt(.5);
        foreach (var parameter in new[] { 0d, .37, Math.PI / 2 })
        {
            var (sin, cos) = Math.SinCos(parameter);
            // Operator #21 first turns and scales the radius-ten circle, then #23 tilts its Y direction.
            var projectedY = 20 * diagonal * cos;
            await Compare(Coordinates(replica.Evaluate(parameter)), [5 - 20 * sin, projectedY, -projectedY],
                "nested replica #33");
        }
    }

    private static async Task CompareReplicaPoints(ICurve3d replica, double[] points, string key)
    {
        for (var i = 0; i < points.Length; i += 4)
            await Compare(Coordinates(replica.Evaluate(points[i])), points.AsSpan(i + 1, 3).ToArray(), key);
    }

    private static async Task Compare(double[] actual, double[] expected, string key)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < actual.Length; i++)
            await GeometryAssert.Close(actual[i], expected[i], $"{key}[{i}]");
    }

    private static double[] Coordinates(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Coordinates(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static StepGeometryReader Reader(ulong? context = null) =>
        new(StepPart21.Parse(Fixture()), context);

    private static Task<StepGeometryReader> ReaderWithOperatorLabels(ulong id, string labels, ulong? context = null)
    {
        var prefix = $"#{id}=CARTESIAN_TRANSFORMATION_OPERATOR_3D";
        return ReaderWithFixtureChange($"{prefix}('','',", $"{prefix}({labels},", context);
    }

    private static async Task<StepGeometryReader> ReaderWithFixtureChange(string original, string replacement, ulong? context = null)
    {
        var fixture = Fixture();
        await Assert.That(fixture.Contains(original, StringComparison.Ordinal)).IsTrue();
        return new(StepPart21.Parse(fixture.Replace(original, replacement, StringComparison.Ordinal)), context);
    }

    private static string Fixture() => File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_instances.stp"));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("step_instances", "TEDTOOLKIT_STEP_INSTANCES_SOLIDCORE_REFERENCE");
}
