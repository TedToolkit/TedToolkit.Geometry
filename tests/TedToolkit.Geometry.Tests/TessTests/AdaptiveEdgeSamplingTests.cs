using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AdaptiveEdgeSamplingTests
{
    [Test]
    public async Task Should_detect_the_quarter_point_deviations_of_a_wire_with_an_inflection()
    {
        var spline = InflectedSpline();
        var wire = Wire(spline, spline.Controls[0], spline.Controls[^1]);
        var chordOnly = BrepTessellator.TessellateAll(wire, new BrepTessellationOptions(.1));
        await Assert.That(chordOnly.EdgeVertices[0].Length).IsGreaterThan(3);
        await Assert.That(chordOnly.Vertices.Any(p => p.Y > 1)).IsTrue();
        await Assert.That(chordOnly.Vertices.Any(p => p.Y < -1)).IsTrue();

        // SolidCore's free-wire default is one fifth of its extent, which is 3 here.
        var mesh = BrepTessellator.TessellateAll(wire, new BrepTessellationOptions(.1, maximumEdgeLength: .6));
        var solidcore = (await ReadSolidCore())["adaptive-inflection"];
        var points = mesh.EdgeVertices[0].Select(index => mesh.Vertices[index]).ToArray();
        await Assert.That(points.Length).IsEqualTo(solidcore.Length / 3);
        await Assert.That(points.Length).IsGreaterThan(3);
        await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
        await Assert.That(points.Any(p => p.Y > 1)).IsTrue();
        await Assert.That(points.Any(p => p.Y < -1)).IsTrue();
        for (var i = 0; i < points.Length; i++)
        {
            await GeometryAssert.Close(points[i].X, solidcore[3 * i], $"SolidCore wire parameter {i}");
            await GeometryAssert.Close(points[i].Y, solidcore[3 * i + 1], $"SolidCore wire height {i}");
        }
        var widths = points.Zip(points.Skip(1), (a, b) => b.X - a.X).ToArray();
        await Assert.That(widths.Max()).IsGreaterThan(1.5 * widths.Min());
    }

    [Test]
    public async Task Should_use_the_actual_adaptive_parameters_in_both_planar_charts_of_a_shared_edge()
    {
        Coordinate3[] points = [new(0, 0, 0), new(3, 0, 0), new(3, 2, 0), new(0, 2, 0), new(0, -2, 0), new(3, -2, 0)];
        EdgeRecord[] edges = [new(InflectedSpline(), 0, 1, 0, 1, false, null), Segment(1, 2), Segment(2, 3),
            Segment(3, 0), Segment(0, 4), Segment(4, 5), Segment(5, 1)];
        var upperPlane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        var lowerPlane = new PlaneSurfaceRecord(new(4, 0, 0), new(0, 1, 0), new(-1, 0, 0));
        var upper = FaceRecord.FromPlane(upperPlane, new(0, -2, 3, 2), [0]);
        var lower = FaceRecord.FromPlane(lowerPlane, new(-2, 1, 2, 4), [1]);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. points.Select(point => new VertexRecord(point, null))], [.. edges],
            [Loop(upperPlane, [new(0), new(1), new(2), new(3)]), Loop(lowerPlane, [new(0, true), new(4), new(5), new(6)])],
            [upper, lower], [new([new(0, false), new(1, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);

        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.1));
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.EdgeVertices[0].Length).IsGreaterThan(3);
        await Assert.That(geometry.Area).IsEqualTo(12d).Within(1e-12);
        await Assert.That(geometry.OpenEdges).IsEqualTo(6);
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await PlanarTessellationTests.CheckDelaunay(mesh);

        EdgeRecord Segment(int start, int end) => new(new SegmentRecord(points[start], points[end]), 0, 1, start, end, false, null);

        LoopRecord Loop(PlanarSurfaceRecord plane, ParameterLoopUse[] uses) =>
            BrepConverter.TryRecoverExactParameterLoop(SurfaceConverter.ToKernel(plane), edges, uses, out var loop)
                ? loop : throw new InvalidOperationException("The edge lies on the plane and has an exact UV curve.");
    }

    [Test]
    public async Task Should_sample_shared_cylinder_rims_once_and_keep_the_shell_watertight()
    {
        const double chord = .015;
        const double maximumLength = .6;
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 5, 2, 10, 0, 360));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(chord, Math.PI / 6, maximumLength));
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measured.OpenEdges).IsEqualTo(0);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();

        var triangleSides = new Dictionary<(int, int), HashSet<int>>();
        foreach (var triangle in mesh.Triangles)
        {
            Add(triangle.A, triangle.B, triangle.Face);
            Add(triangle.B, triangle.C, triangle.Face);
            Add(triangle.C, triangle.A, triangle.Face);
        }

        for (var edge = 0; edge < record.Edges.Length; edge++)
        {
            var definition = record.Edges[edge];
            var nodes = mesh.EdgeVertices[edge];
            await Assert.That((int?)nodes[0]).IsEqualTo(mesh.TopologicalVertices[definition.StartVertex!.Value]);
            await Assert.That((int?)nodes[^1]).IsEqualTo(mesh.TopologicalVertices[definition.EndVertex!.Value]);
            for (var i = 1; i < nodes.Length; i++)
            {
                var a = mesh.Vertices[nodes[i - 1]];
                var b = mesh.Vertices[nodes[i]];
                var length = double.Hypot(double.Hypot(b.X - a.X, b.Y - a.Y), b.Z - a.Z);
                await Assert.That(length).IsLessThanOrEqualTo(maximumLength + 1e-9);
                if (definition.CurveLabel is CircleRecord rim)
                {
                    var midpointRadius = double.Hypot(.5 * (a.X + b.X) - rim.Center.X, .5 * (a.Y + b.Y) - rim.Center.Y);
                    await Assert.That(rim.Radius - midpointRadius).IsLessThanOrEqualTo(chord + 1e-10);
                    var sides = triangleSides[Side(nodes[i - 1], nodes[i])];
                    var nativeUses = definition.Uses!.Value.Select(use => use.Face).ToArray();
                    await Assert.That(nativeUses.Length).IsEqualTo(2);
                    await Assert.That(sides.SetEquals(nativeUses)).IsTrue();
                }
            }
        }

        void Add(int a, int b, int face)
        {
            var side = Side(a, b);
            if (!triangleSides.TryGetValue(side, out var faces))
                triangleSides.Add(side, faces = []);
            faces.Add(face);
        }

        static (int, int) Side(int a, int b) => a < b ? (a, b) : (b, a);
    }

    [Test]
    public async Task Should_keep_four_spans_for_a_closed_edge_below_the_facet_angle_floor()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, .001));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.5, Math.PI / 36));
        var nodes = mesh.EdgeVertices.Single();
        await Assert.That(nodes.Length).IsEqualTo(5);
        await Assert.That(nodes[0]).IsEqualTo(nodes[^1]);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(2);
        await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_report_a_sharp_corner_that_reaches_the_depth_limit()
    {
        var spline = new SplineCurveRecord(1, [new(10, 0, 4), new(10, 2, 20), new(10, 6, 4)], [0, 0, 1d / 3, 1, 1], []);
        // The furthest quarter-sample or endpoint is sqrt(45) from the native extent centroid.
        var settings = new BrepTessellationOptions(.01, maximumEdgeLength: .4 * Math.Sqrt(45));
        var mesh = BrepTessellator.TessellateAll(Wire(spline, spline.Controls[0], spline.Controls[^1]), settings);
        var cap = mesh.EdgeSamplingLimits.Single();
        var native = (await ReadSolidCore())["adaptive-cap"];
        await Assert.That(mesh.EdgeVertices[0].Length).IsEqualTo((int)native[0]);
        await Assert.That(native[1]).IsEqualTo(1d);
        await Assert.That(cap.Edge).IsEqualTo(0);
        await Assert.That(cap.Reason).IsEqualTo(EdgeSamplingLimitReason.Depth);
        await GeometryAssert.Close(cap.MaximumChordError, native[2], "corner chord error");
        await GeometryAssert.Close(cap.MaximumCriterionRatio, native[3], "corner turn excess");
    }

    [Test]
    public async Task Should_split_lines_evenly_and_preserve_the_vertices_at_the_sample_limit()
    {
        var start = new Coordinate3(300.1, -4, 8);
        var end = new Coordinate3(305.1, -4, 8);
        var record = Wire(new SegmentRecord(start, end), start, end);
        var regular = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01, maximumEdgeLength: 1.2));
        await Assert.That(regular.EdgeVertices[0].Length).IsEqualTo(6);
        await Assert.That(regular.EdgeSamplingLimits.IsEmpty).IsTrue();
        var points = regular.EdgeVertices[0].Select(index => regular.Vertices[index]).ToArray();
        for (var i = 0; i < points.Length; i++)
            await Assert.That(points[i].X).IsEqualTo(start.X + i).Within(1e-12);

        var dense = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01, maximumEdgeLength: 1e-6));
        var cap = dense.EdgeSamplingLimits.Single();
        await Assert.That(dense.EdgeVertices[0].Length).IsEqualTo(20_000);
        await Assert.That(cap.Reason).IsEqualTo(EdgeSamplingLimitReason.SampleCount);
        await Assert.That(cap.MaximumChordError).IsEqualTo(0d);
        await Assert.That(cap.MaximumCriterionRatio).IsGreaterThan(1);
        await Assert.That(dense.Vertices[dense.EdgeVertices[0][0]]).IsEqualTo(start);
        await Assert.That(dense.Vertices[dense.EdgeVertices[0][^1]]).IsEqualTo(end);

        var largeStart = new Coordinate3(18014398509481984d, 0, 0);
        var largeEnd = largeStart with { X = largeStart.X + 16 };
        var largeLine = Wire(new SegmentRecord(largeStart, largeEnd), largeStart, largeEnd);
        var rounded = BrepTessellator.TessellateAll(largeLine, new BrepTessellationOptions(.01, maximumEdgeLength: 1));
        var unique = rounded.EdgeVertices[0].Select(i => rounded.Vertices[i]).ToArray();
        await Assert.That(unique.Length).IsEqualTo(5);
        await Assert.That(unique.Distinct().Count()).IsEqualTo(unique.Length);
        await Assert.That(rounded.EdgeSamplingLimits.Single().Reason).IsEqualTo(EdgeSamplingLimitReason.ParameterResolution);
        await Assert.That(rounded.EdgeSamplingLimits.Single().MaximumCriterionRatio).IsEqualTo(4d);
    }

    [Test]
    public async Task Should_keep_both_endpoints_at_the_adaptive_cap_without_a_size_field()
    {
        // The unit arc exceeds this sag tolerance at depth 14 and meets it at depth 15.
        // Without the node cap, reaching depth 15 everywhere would take 32,768 chords.
        const double chordTolerance = 2e-10;
        var start = new Coordinate3(1, 0, 0);
        var (sin, cos) = Math.SinCos(1);
        var end = new Coordinate3(cos, sin, 0);
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 1);
        var mesh = BrepTessellator.TessellateAll(Wire(circle, start, end), new BrepTessellationOptions(chordTolerance));

        var nodes = mesh.EdgeVertices.Single();
        await Assert.That(nodes.Length).IsEqualTo(20_001);
        await Assert.That(nodes.Distinct().Count()).IsEqualTo(nodes.Length);
        await Assert.That((int?)nodes[0]).IsEqualTo(mesh.TopologicalVertices[0]);
        await Assert.That((int?)nodes[^1]).IsEqualTo(mesh.TopologicalVertices[1]);
        await Assert.That(mesh.Vertices[nodes[0]]).IsEqualTo(start);
        await Assert.That(mesh.Vertices[nodes[^1]]).IsEqualTo(end);
        await Assert.That(mesh.Triangles.IsEmpty).IsTrue();

        var limit = mesh.EdgeSamplingLimits.Single();
        await Assert.That(limit.Edge).IsEqualTo(0);
        await Assert.That(limit.Reason).IsEqualTo(EdgeSamplingLimitReason.SampleCount);
        await Assert.That(limit.MaximumChordError).IsGreaterThan(chordTolerance);
        await Assert.That(limit.IsWithinChordTolerance is false).IsTrue();
    }

    /// <summary>Verifies that edge-cap reports distinguish chord error from unmet length and turn constraints.</summary>
    [Test]
    [Arguments("edge-depth", false, true)]
    [Arguments("edge-chord-depth", false, false)]
    [Arguments("edge-nodes", true, true)]
    public async Task Should_report_whether_a_capped_edge_stays_inside_the_chord_tolerance(string key, bool isLine, bool within)
    {
        var native = (await SolidCoreReference.ReadObservations("tessellation_diagnostics",
            "TEDTOOLKIT_TESSELLATION_DIAGNOSTICS_REFERENCE"))[key];
        var start = isLine ? new Coordinate3(300.1, -4, 8) : new(10, 0, 4);
        var end = isLine ? new Coordinate3(305.1, -4, 8) : new(10, 6, 4);
        CurveRecord curve = isLine ? new SegmentRecord(start, end)
            : new SplineCurveRecord(1, [start, new(10, 2, 20), end], [0, 0, 1d / 3, 1, 1], []);
        var settings = new BrepTessellationOptions(native[5], maximumEdgeLength: isLine ? 1 : .4 * Math.Sqrt(45))
        {
            MaximumEdgeLengthAt = isLine ? _ => 1e-6 : null,
        };
        var mesh = BrepTessellator.TessellateAll(Wire(curve, start, end), settings);
        var report = mesh.EdgeSamplingLimits.Single();
        var cap = native[2] == 1 ? EdgeSamplingLimitReason.Depth : EdgeSamplingLimitReason.SampleCount;
        await Assert.That(report.Edge).IsEqualTo((int)native[0]);
        await Assert.That(report.Reason).IsEqualTo(cap);
        var nodes = mesh.EdgeVertices[0];
        await Assert.That(nodes.Length).IsEqualTo((int)native[1]);
        if (isLine)
        {
            await Assert.That(nodes.Distinct().Count()).IsEqualTo(nodes.Length);
            await Assert.That(mesh.Vertices[nodes[0]]).IsEqualTo(start);
            await Assert.That(mesh.Vertices[nodes[^1]]).IsEqualTo(end);
        }
        await Assert.That(report.MaximumChordError).IsEqualTo(native[3]).Within(1e-14);
        await Assert.That(report.MaximumCriterionRatio / native[4]).IsEqualTo(1d).Within(2e-9);
        await Assert.That(report.ChordTolerance.GetValueOrDefault()).IsEqualTo(native[5]);
        await Assert.That(native[6] == 1).IsEqualTo(within);
        await Assert.That(report.IsWithinChordTolerance).IsEqualTo((bool?)within);
    }

    private static BrepRecord Wire(CurveRecord curve, Coordinate3 start, Coordinate3 end) =>
        new(BrepRecord.CurrentVersion, [new(start, null), new(end, null)], [new(curve, 0, 1, 0, 1, false, null)],
            [], [], [new([], [0])], [new(true, false, [new(0, false)])]);

    private static SplineCurveRecord InflectedSpline() =>
        new(3, [new(0, 0, 0), new(1, 4, 0), new(2, -4, 0), new(3, 0, 0)], [0, 0, 0, 0, 1, 1, 1, 1], []);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("step_instances", "TEDTOOLKIT_STEP_INSTANCES_SOLIDCORE_REFERENCE");
}
