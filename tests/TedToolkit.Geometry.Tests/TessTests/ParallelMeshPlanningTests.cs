using System.Collections.Concurrent;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class ParallelMeshPlanningTests
{
    /// <summary>Preserves planned geometry and shared indexing across serial and parallel face sizing and edge sampling.</summary>
    [Test]
    public async Task Should_match_the_pinned_plan_when_independent_jobs_run_in_parallel()
    {
        var (input, native) = await SolidCoreReference.ReadRecord("prepared_geometry",
            "TEDTOOLKIT_PREPARED_GEOMETRY_REFERENCE", "parallel-mesh-input");
        var record = BrepConverter.FromSolidCoreRecord(input);
        var serial = BrepTessellator.PrepareAvailable(record, Options(1)).Evaluate();
        var plan = BrepTessellator.PrepareAvailable(record, Options(4));
        var parallel = plan.Evaluate();
        var expected = native["parallel-mesh"];

        await Assert.That(plan.GetFacesWithTriangles().SequenceEqual(expected[2..].Select(value => value == 1))).IsTrue();
        await Assert.That(parallel.UnmeshedFaces.IsEmpty && parallel.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(parallel.Vertices.SequenceEqual(serial.Vertices)).IsTrue();
        await Assert.That(parallel.Triangles.SequenceEqual(serial.Triangles)).IsTrue();
        await Assert.That(parallel.CornerNormals.SequenceEqual(serial.CornerNormals)).IsTrue();
        await Assert.That(parallel.EdgeSamplingLimits.SequenceEqual(serial.EdgeSamplingLimits)).IsTrue();
        await Assert.That(parallel.EdgeVertices.Zip(serial.EdgeVertices, (a, b) => a.SequenceEqual(b)).All(same => same)).IsTrue();

        var measures = HollowCylinderTests.MeasureMesh(parallel);
        await Assert.That(measures.OpenEdges).IsEqualTo(0);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        await Assert.That(measures.Area).IsEqualTo(expected[0]).Within(4);
        await Assert.That(measures.Volume).IsEqualTo(expected[1]).Within(4);
        var edges = parallel.EdgeVertices.Zip(parallel.EdgeFaces).SelectMany(edge => new[]
            { (double)edge.First.Length, (double)edge.Second.Length });
        await Assert.That(edges.SequenceEqual(native["parallel-mesh-edges"])).IsTrue();
        await Assert.That(() => Options(0)).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Preserves strict mesh indices, prepared samples, and native measurements across edge scheduling degrees.</summary>
    [Test]
    public async Task Should_preserve_the_strict_mesh_and_plan_when_edges_are_read_in_parallel()
    {
        var (input, native) = await SolidCoreReference.ReadRecord("prepared_geometry",
            "TEDTOOLKIT_PREPARED_GEOMETRY_REFERENCE", "parallel-mesh-input");
        var record = BrepConverter.FromSolidCoreRecord(input);
        var serial = BrepTessellator.Tessellate(record, Options(1));
        var parallel = BrepTessellator.Tessellate(record, Options(4));
        var serialPlan = BrepTessellator.Prepare(record, Options(1));
        var parallelPlan = BrepTessellator.Prepare(record, Options(4));
        await AssertSameMesh(parallel, serial);
        await AssertSameMesh(serialPlan.Evaluate(), serial);
        await AssertSameMesh(parallelPlan.Evaluate(), serial);

        var expected = native["parallel-mesh"];
        await Assert.That(parallelPlan.GetFacesWithTriangles().SequenceEqual(expected[2..].Select(value => value == 1))).IsTrue();
        var edges = parallel.EdgeVertices.Zip(parallel.EdgeFaces).SelectMany(edge => new[]
            { (double)edge.First.Length, (double)edge.Second.Length });
        await Assert.That(edges.SequenceEqual(native["parallel-mesh-edges"])).IsTrue();
        var measures = HollowCylinderTests.MeasureMesh(parallel);
        await Assert.That(measures.OpenEdges).IsEqualTo(0);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        await Assert.That(measures.Area).IsEqualTo(expected[0]).Within(4);
        await Assert.That(measures.Volume).IsEqualTo(expected[1]).Within(4);
    }

    /// <summary>Ignores unrelated wires in strict solid-only geometry and retains their original refusal when requested.</summary>
    [Test]
    public async Task Should_keep_unrequested_wires_unsampled_in_the_strict_mesh_and_plan()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5));
        var exterior = Enumerable.Range(0, source.Regions.Length).Single(i => source.Regions[i].IsExterior);
        var firstWire = source.Edges.Length;
        var firstVertex = source.Vertices.Length;
        var start = new Coordinate3(7, 0, 1);
        var end = new Coordinate3(8, 0, 1);
        var wire = new EdgeRecord(new SegmentRecord(start, end), 0, 1, firstVertex, firstVertex + 1, false, null) { Uses = [] };
        var singular = new HomogeneousSplineCurveRecord(1, [new(start, 1), new(new(-end.X, -end.Y, -end.Z), -1)], [0, 0, 1, 1]);
        var record = source with
        {
            Vertices = [.. source.Vertices, new(start, null), new(end, null)],
            Edges = [.. source.Edges, wire, wire with { Curve = singular }],
            Shells = [.. source.Shells, new ShellRecord([], [firstWire, firstWire + 1])],
            Regions = source.Regions.SetItem(exterior, source.Regions[exterior] with
            {
                Shells = [.. source.Regions[exterior].Shells, new(source.Shells.Length, false)],
            }),
        };
        var serialSettings = new BrepTessellationOptions(.02);
        var parallelSettings = new BrepTessellationOptions(.02) { MaximumPlanningDegreeOfParallelism = 4 };
        var serial = BrepTessellator.Tessellate(record, serialSettings);
        var parallel = BrepTessellator.Tessellate(record, parallelSettings);
        var prepared = BrepTessellator.Prepare(record, parallelSettings).Evaluate();

        await AssertSameMesh(parallel, serial);
        await Assert.That(parallel.Triangles.IsEmpty).IsFalse();
        await Assert.That(parallel.EdgeVertices[firstWire].IsEmpty && parallel.EdgeVertices[firstWire + 1].IsEmpty).IsTrue();
        await Assert.That(prepared.EdgeVertices[firstWire].IsEmpty && prepared.EdgeVertices[firstWire + 1].IsEmpty).IsTrue();
        var serialError = (await Assert.That(() => BrepTessellator.TessellateAll(record, serialSettings)).Throws<ArithmeticException>())!;
        var parallelError = (await Assert.That(() => BrepTessellator.TessellateAll(record, parallelSettings)).Throws<ArithmeticException>())!;
        var preparedError = (await Assert.That(() => BrepTessellator.Prepare(record, parallelSettings, includeOpenGeometry: true))
            .Throws<ArithmeticException>())!;
        await Assert.That(parallelError.Message).IsEqualTo(serialError.Message);
        await Assert.That(preparedError.Message).IsEqualTo(serialError.Message);
    }

    /// <summary>Maintains strict callback order and thread affinity with an opt-in parallel planning degree.</summary>
    [Test]
    public async Task Should_invoke_the_strict_size_callback_serially_in_the_original_order()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5));
        var caller = Environment.CurrentManagedThreadId;
        var (serial, serialCalls) = Run(1);
        var (parallel, parallelCalls) = Run(4);

        await AssertSameMesh(parallel, serial);
        await Assert.That(serialCalls.Length).IsGreaterThan(0);
        await Assert.That(parallelCalls.All(call => call.Thread == caller)).IsTrue();
        await Assert.That(parallelCalls.SequenceEqual(serialCalls)).IsTrue();

        (BrepMesh Mesh, (Point3d Point, int Thread)[] Calls) Run(int degree)
        {
            var calls = new ConcurrentQueue<(Point3d Point, int Thread)>();
            var options = new BrepTessellationOptions(.05, maximumEdgeLength: 10)
            {
                MaximumPlanningDegreeOfParallelism = degree,
                MaximumEdgeLengthAt = point =>
                {
                    calls.Enqueue((point, Environment.CurrentManagedThreadId));
                    return double.PositiveInfinity;
                },
            };
            return (BrepTessellator.Tessellate(source, options), calls.ToArray());
        }
    }

    private static async Task AssertSameMesh(BrepMesh observed, BrepMesh expected)
    {
        await Assert.That(observed.Vertices.SequenceEqual(expected.Vertices)).IsTrue();
        await Assert.That(observed.Triangles.SequenceEqual(expected.Triangles)).IsTrue();
        await Assert.That(observed.CornerNormals.SequenceEqual(expected.CornerNormals)).IsTrue();
        await Assert.That(observed.EdgeSamplingLimits.SequenceEqual(expected.EdgeSamplingLimits)).IsTrue();
        await Assert.That(observed.EdgeVertices.Length).IsEqualTo(expected.EdgeVertices.Length);
        await Assert.That(observed.EdgeFaces.Length).IsEqualTo(expected.EdgeFaces.Length);
        await Assert.That(observed.EdgeVertices.Zip(expected.EdgeVertices, (a, b) => a.SequenceEqual(b)).All(same => same)).IsTrue();
        await Assert.That(observed.EdgeFaces.Zip(expected.EdgeFaces, (a, b) => a.SequenceEqual(b)).All(same => same)).IsTrue();
    }

    private static BrepTessellationOptions Options(int degree) => new(.02)
    {
        IncludeCornerNormals = true,
        UseFaceSizing = true,
        MaximumPlanningDegreeOfParallelism = degree,
    };
}
