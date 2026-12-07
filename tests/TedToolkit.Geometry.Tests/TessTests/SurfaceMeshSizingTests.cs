using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SurfaceMeshSizingTests
{
    [Test]
    public async Task Should_match_cylinder_sizes_from_chord_angle_and_the_body_floor()
    {
        var native = await ReadSolidCore();
        foreach (var (key, radius, height, chord, angle) in new (string, double, double, double, double?)[]
        {
            ("cylinder-chord", 3, 5, .01, null),
            ("cylinder-angle", 3, 5, .25, Math.PI / 36),
            ("cylinder-floor", .05, 80, .1, Math.PI / 6),
        })
        {
            var record = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, radius, height));
            var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(chord, angle) { UseFaceSizing = true });
            var seam = record.Edges.IndexOf(record.Edges.Single(edge => edge.Curve is SegmentRecord));
            var points = mesh.EdgeVertices[seam].Select(i => mesh.Vertices[i]).OrderBy(point => point.Z).ToArray();
            await ComparePoints(points, native[key], key);
            await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue().Because(key);
            var measures = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That(measures.OpenEdges).IsEqualTo(0).Because(key);
            await Assert.That(measures.InvalidEdges).IsEqualTo(0).Because(key);
        }
    }

    [Test]
    public async Task Should_share_the_curved_faces_size_with_the_adjacent_plane()
    {
        var native = await ReadSolidCore();
        var settings = new BrepTessellationOptions(.007) { UseFaceSizing = true };
        foreach (var (key, lift) in new[] { ("flat-spline", 0d), ("bent-spline", .5) })
        {
            var record = JoinedSheets(lift);
            var mesh = BrepTessellator.TessellateAll(record, settings);
            var counts = mesh.EdgeVertices.Select(edge => (double)edge.Length).ToArray();
            await Assert.That(counts.AsSpan().SequenceEqual(native[key])).IsTrue().Because(key);
            var shared = mesh.EdgeVertices[0];
            await ComparePoints(shared.Select(i => mesh.Vertices[i]).ToArray(), native[$"{key}-shared"], key);
            await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
            for (var i = 1; i < shared.Length; i++)
            {
                var a = shared[i - 1];
                var b = shared[i];
                var adjacent = mesh.Triangles.Where(t => Contains(t, a) && Contains(t, b)).Select(t => t.Face).Order().ToArray();
                await Assert.That(adjacent.AsSpan().SequenceEqual([0, 1])).IsTrue().Because($"{key}, shared span {i}");
            }
            await Assert.That(HollowCylinderTests.MeasureMesh(mesh).InvalidEdges).IsEqualTo(0);
        }

        var explicitlySized = BrepTessellator.TessellateAll(JoinedSheets(.5),
            new BrepTessellationOptions(.007, maximumEdgeLength: .85) { UseFaceSizing = true });
        await Assert.That(explicitlySized.EdgeVertices[0].Length).IsEqualTo(6);
        await Assert.That(explicitlySized.EdgeVertices[5].Length).IsEqualTo(6);

        static bool Contains(MeshTriangle t, int vertex) => t.A == vertex || t.B == vertex || t.C == vertex;
    }

    [Test]
    public async Task Should_size_a_wire_by_its_edge_samples_when_its_vertices_cluster()
    {
        var start = new Coordinate3(500, 0, 0);
        var end = new Coordinate3(500, 0, .2);
        var rim = BrepConverter.WithAnalyticEdgeForm(
            new(new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 500), 0, Math.Tau, 0, 0, false, null));
        var line = new EdgeRecord(new SegmentRecord(start, end), 0, 1, 0, 1, false, null);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [new(start, null), new(end, null)], [rim, line],
            [], [], [new([], [0]), new([], [1])], [new(true, false, [new(0, false), new(1, false)])]);
        var settings = new BrepTessellationOptions(.15) { UseFaceSizing = true };
        var expected = (await ReadSolidCore())["wire-extent"];
        var pose = new Transform3d(new(10, -27, 33), new(0, 1, 0), new(0, 0, 1), new(1, 0, 0));
        var moved = BrepConverter.ToRecord(BrepConverter.ToKernel(record, validateTopology: true).Transform(pose));
        foreach (var fixture in new[] { record, moved })
        {
            var mesh = BrepTessellator.TessellateAll(fixture, settings);
            var counts = mesh.EdgeVertices.Select(edge => (double)edge.Length).ToArray();
            await Assert.That(counts.AsSpan().SequenceEqual(expected)).IsTrue();
            await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
            await Assert.That(mesh.EdgeVertices[0][0]).IsEqualTo(mesh.EdgeVertices[0][^1]);
        }
    }

    [Test]
    public async Task Should_increase_triangle_density_where_the_local_length_is_smaller()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 20, 10, 5));
        var specification = new BrepMeshSpecification(.01, maximumSideLength: 2);
        var modelSize = Math.Sqrt(525);
        var uniform = BrepTessellator.CreateMesh(record, specification, modelSize);
        var sized = BrepTessellator.CreateMesh(record, specification, modelSize,
            p => DistanceFromCenter(p.X, p.Y, p.Z) < 3 ? 1 : double.PositiveInfinity);
        var before = MeasureRegion(uniform);
        var after = MeasureRegion(sized);
        var native = await ReadSolidCore();
        var region = native["local-box-region"];
        await Assert.That(after.Count).IsGreaterThan(before.Count);
        await Assert.That(after.MaximumSide).IsGreaterThan(0);
        await Assert.That(after.MaximumSide).IsLessThanOrEqualTo(1.5 + 1e-9);
        await Assert.That(region[2]).IsGreaterThan(region[0]);
        await Assert.That(region[3]).IsLessThanOrEqualTo(1.5 + 1e-9);
        var observed = HollowCylinderTests.MeasureMesh(sized);
        var nativeSized = native["local-box-sized"];
        await Assert.That(observed.OpenEdges).IsEqualTo((int)nativeSized[2]);
        await Assert.That(observed.InvalidEdges).IsEqualTo((int)nativeSized[3]);
        await Assert.That(observed.Euler).IsEqualTo((int)nativeSized[4]);
        await Assert.That(observed.Area).IsEqualTo(nativeSized[5]).Within(1e-9);
        await Assert.That(observed.Volume).IsEqualTo(nativeSized[6]).Within(1e-9);
        await Assert.That(observed.Area).IsEqualTo(700).Within(1e-9);
        await Assert.That(observed.Volume).IsEqualTo(1000).Within(1e-9);
        await Assert.That(sized.FaceRefinementLimits.IsEmpty).IsTrue();

        static (int Count, double MaximumSide) MeasureRegion(BrepMesh mesh)
        {
            var count = 0;
            var longest = 0d;
            foreach (var t in mesh.Triangles)
            {
                var (a, b, c) = (mesh.Vertices[t.A], mesh.Vertices[t.B], mesh.Vertices[t.C]);
                if (DistanceFromCenter((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3, (a.Z + b.Z + c.Z) / 3) < 2.5)
                    count++;
                CheckSide(a, b);
                CheckSide(b, c);
                CheckSide(c, a);
            }
            return (count, longest);

            void CheckSide(Coordinate3 a, Coordinate3 b)
            {
                if (DistanceFromCenter((a.X + b.X) * .5, (a.Y + b.Y) * .5, (a.Z + b.Z) * .5) < 2.5)
                    longest = Math.Max(longest, double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z));
            }
        }

        static double DistanceFromCenter(double x, double y, double z) => double.Hypot(double.Hypot(x - 10, y - 5), z - 5);
    }

    [Test]
    public async Task Should_sample_a_line_and_arc_at_the_local_chord_midpoint_with_both_baselines()
    {
        Coordinate3[] points = [new(0, 0, 0), new(8, 0, 0), new(4, 0, 3), new(0, 4, 3)];
        var arc = new SplineCurveRecord(2, [points[2], new(4, 4, 3), points[3]], [0, 0, 0, 1, 1, 1],
            [1, Math.Sqrt(.5), 1]);
        EdgeRecord[] edges = [new(new SegmentRecord(points[0], points[1]), 0, 1, 0, 1, false, null),
            new(arc, 0, 1, 2, 3, false, null)];
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. points.Select(p => new VertexRecord(p, null))], [.. edges],
            [], [], [new([], [0]), new([], [1])], [new(true, false, [new(0, false), new(1, false)])]);
        var native = await ReadSolidCore();
        var sized = BrepTessellator.TessellateAvailable(record, new BrepTessellationOptions(.2)
        {
            MaximumEdgeLengthAt = SizeAt,
            MaximumPlanningDegreeOfParallelism = 2,
        });
        await ComparePoints(sized.EdgeVertices[0].Select(i => sized.Vertices[i]).ToArray(), native["local-wire-line"], "local-wire-line");
        await ComparePoints(sized.EdgeVertices[1].Select(i => sized.Vertices[i]).ToArray(), native["local-wire-arc"], "local-wire-arc");
        await Assert.That(sized.EdgeSamplingLimits.IsEmpty).IsTrue();
        await Assert.That(sized.Triangles.IsEmpty).IsTrue();

        var explicitBaseline = BrepTessellator.TessellateAll(record,
            new BrepTessellationOptions(.2, maximumEdgeLength: 2) { MaximumEdgeLengthAt = SizeAt });
        double[] expectedX = [0, .5, 1, 1.5, 2, 2.5, 3, 4, 6, 8];
        await Assert.That(explicitBaseline.EdgeVertices[0].Select(i => explicitBaseline.Vertices[i].X).SequenceEqual(expectedX)).IsTrue();

        static double SizeAt(Point3d p) => p.X < 3.5 ? .6 : double.NaN;
    }

    [Test]
    public async Task Should_treat_invalid_or_larger_local_lengths_as_the_baseline()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 4, 3, 2));
        var baseline = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01, maximumEdgeLength: 1.3)
        {
            RefineSurfaceInterior = true,
        });
        foreach (var value in new[] { 0d, -1, double.NaN, double.PositiveInfinity, 9 })
        {
            var observed = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01, maximumEdgeLength: 1.3)
            {
                MaximumEdgeLengthAt = _ => value,
            });
            await Assert.That(observed.Vertices.SequenceEqual(baseline.Vertices)).IsTrue().Because($"size {value:R}");
            await Assert.That(observed.Triangles.SequenceEqual(baseline.Triangles)).IsTrue().Because($"size {value:R}");
        }
    }

    [Test]
    public async Task Should_allow_tighter_seed_spacing_only_at_the_candidate_local_size()
    {
        var spacing = new SpatialSeedSpacing(1, default);
        spacing.AddBoundary(default);
        await Assert.That(spacing.TryAddSeed(new(.6, 0, 0), 1)).IsFalse();
        await Assert.That(spacing.TryAddSeed(new(.6, 0, 0), .5)).IsTrue();
        await Assert.That(spacing.TryAddSeed(new(.9, 0, 0), .5)).IsFalse();
        await Assert.That(spacing.TryAddSeed(new(1.05, 0, 0), .5)).IsTrue();
    }

    [Test]
    public async Task Should_recheck_local_size_after_a_shared_edge_is_split_for_triangle_quality()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 4, 1, 1));
        var settings = new BrepTessellationOptions(.01, maximumEdgeLength: 100)
        {
            MinimumTriangleAngleRadians = 25 * Math.PI / 180,
            MaximumEdgeLengthAt = p => Math.Abs(p.X - 1) < .125 ? 1.5 : double.PositiveInfinity,
        };
        var mesh = BrepTessellator.TessellateAll(record, settings);
        var longEdges = mesh.EdgeVertices.Select(edge => edge.Select(i => mesh.Vertices[i].X).Order().ToArray())
            .Where(x => x[0] == 0 && x[^1] == 4).ToArray();
        await Assert.That(longEdges.Length).IsEqualTo(4);
        foreach (var edge in longEdges)
        {
            await Assert.That(edge.Contains(2)).IsTrue();
            await Assert.That(edge.Contains(1)).IsTrue();
        }
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(observed.OpenEdges).IsEqualTo(0);
        await Assert.That(observed.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
    }

    private static BrepRecord JoinedSheets(double lift)
    {
        Coordinate3[] points = [new(-2, -1.5, lift), new(2, -1.5, -lift), new(2, 1.5, lift), new(-2, 1.5, -lift),
            new(-2, -4.5, lift), new(2, -4.5, -lift)];
        EdgeRecord[] edges = [Edge(0, 1), Edge(1, 2), Edge(2, 3), Edge(3, 0), Edge(0, 4), Edge(4, 5), Edge(5, 1)];
        var spline = new SplineSurfaceRecord(1, 1, [points[0], points[3], points[1], points[2]], [0, 0, 1, 1], [0, 0, 1, 1], []);
        var plane = new PlaneSurfaceRecord(points[1], new(-4, 0, 2 * lift), new(0, -3, 0));
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. points.Select(point => new VertexRecord(point, null))], [.. edges],
            [Loop([0, 1, 2, 3], false), Loop([0, 4, 5, 6], true)],
            [new(spline, [0], false, null), FaceRecord.FromPlane(plane, new(0, 0, 1, 1), [1])],
            [new([new(0, false), new(1, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;

        EdgeRecord Edge(int a, int b) => new(new SegmentRecord(points[a], points[b]), 0, 1, a, b, false, null);

        static LoopRecord Loop(int[] ids, bool reverseFirst)
        {
            Coordinate2[] chart = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
            var trims = new TrimRecord[chart.Length];
            for (var i = 0; i < chart.Length; i++)
            {
                var start = chart[i];
                var end = chart[(i + 1) % chart.Length];
                var reversed = i == 0 && reverseFirst;
                if (reversed)
                    (start, end) = (end, start);
                trims[i] = new(ids[i], null, reversed, new SplineCurve2dRecord(1, [start, end], [0, 0, 1, 1]));
            }
            return new([.. trims]);
        }
    }

    private static async Task ComparePoints(Coordinate3[] points, double[] expected, string key)
    {
        await Assert.That(points.Length).IsEqualTo(expected.Length / 3).Because(key);
        for (var i = 0; i < points.Length; i++)
        {
            await GeometryAssert.Close(points[i].X, expected[3 * i], key);
            await GeometryAssert.Close(points[i].Y, expected[1 + 3 * i], key);
            await GeometryAssert.Close(points[i].Z, expected[2 + 3 * i], key);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("mesh_sizing", "TEDTOOLKIT_MESH_SIZING_SOLIDCORE_REFERENCE");
}
