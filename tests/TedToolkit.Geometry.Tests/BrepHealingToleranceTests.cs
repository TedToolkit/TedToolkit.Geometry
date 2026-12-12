using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tests.BrepTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepHealingToleranceTests
{
    /// <summary>Compares the native tolerance findings, histograms and repaired zones on each topology tier.</summary>
    [Test]
    [Arguments("box")]
    [Arguments("small-box")]
    [Arguments("large-box")]
    [Arguments("loose-vertex")]
    [Arguments("lifted-edge")]
    [Arguments("edge-limit")]
    [Arguments("degenerate-edge")]
    [Arguments("wire")]
    public async Task Should_match_the_native_measurements_and_ordered_tolerance_repairs(string name)
    {
        var reference = await SolidCoreReference.ReadObservations("healing_tolerances", "TEDTOOLKIT_HEALING_TOLERANCES_REFERENCE");
        var body = CreateFixture(name);
        var update = body.NormalizeHealingTolerances();
        var analysis = update.Analysis;
        var stats = reference[$"{name}-stats"];
        var edges = analysis.Edges.Select(edge => edge.Findings).ToArray();
        var vertices = analysis.Vertices.Select(vertex => vertex.Findings).ToArray();
        var faces = analysis.Faces.Select(face => face.Findings).ToArray();
        int[] counts =
        [
            Count(edges, BrepHealingFindings.SmallTolerance), Count(edges, BrepHealingFindings.LargeTolerance),
            Count(edges, BrepHealingFindings.LargeGap), Count(edges, BrepHealingFindings.DegenerateEdge),
            Count(edges, BrepHealingFindings.UncontainedEdge), Count(vertices, BrepHealingFindings.SmallTolerance),
            Count(vertices, BrepHealingFindings.LargeTolerance), Count(vertices, BrepHealingFindings.LargeGap),
            Count(faces, BrepHealingFindings.SmallTolerance), Count(faces, BrepHealingFindings.LargeTolerance),
        ];
        await CompareSequence(counts.Select(count => (double)count), reference[$"{name}-findings"], "findings");
        await CompareSequence(analysis.EdgeLengths.Select(ToDouble), reference[$"{name}-lengths"], "edge length buckets");
        await CompareSequence(analysis.LoopGaps.Select(ToDouble), reference[$"{name}-loop-gaps"], "loop junction buckets");
        await CompareSequence(analysis.EdgeFaceGaps.Select(ToDouble), reference[$"{name}-edge-face-gaps"], "edge-to-face buckets");
        await CompareSequence(analysis.VertexEdgeGaps.Select(ToDouble), reference[$"{name}-vertex-edge-gaps"], "vertex-to-edge buckets");
        await CompareSequence(analysis.VertexFaceGaps.Select(ToDouble), reference[$"{name}-vertex-face-gaps"], "vertex-to-face buckets");
        await CompareSequence([analysis.LongestEdge, analysis.ShortestEdge!.Value, analysis.AverageEdgeLength,
            analysis.MeasuredNondegenerateEdgeCount, update.ModelSizeEstimate, update.Body.Tolerance], stats, "model statistics");

        await CompareSequence(update.Body.Faces.ToArray().Select(f => f.Tolerance).Order(), reference[$"{name}-face-zones"], "face zones");
        var edgeZones = update.Body.Edges.ToArray().Select(e => e.Tolerance).Order().ToArray();
        var vertexZones = update.Body.Vertices.ToArray().Select(v => v.Tolerance).Order().ToArray();
        await CompareSequence(edgeZones, reference[$"{name}-edge-zones"], "edge zones");
        await CompareSequence(vertexZones, reference[$"{name}-vertex-zones"], "vertex zones");
        await Assert.That(update.Body.Faces.Length).IsEqualTo(body.Faces.Length);
        await Assert.That(update.Body.Edges.Length).IsEqualTo(body.Edges.Length);
        await Assert.That(update.Body.Vertices.Length).IsEqualTo(body.Vertices.Length);
        await Assert.That(analysis.Faces.Select(f => f.Tolerance).SequenceEqual(body.Faces.ToArray().Select(f => f.Tolerance))).IsTrue();
        await Assert.That(analysis.Edges.Select(e => e.Tolerance).SequenceEqual(body.Edges.ToArray().Select(e => e.Tolerance))).IsTrue();
        await Assert.That(analysis.Vertices.Select(v => v.Tolerance).SequenceEqual(body.Vertices.ToArray().Select(v => v.Tolerance))).IsTrue();

        static double ToDouble(long value) => value;
    }

    /// <summary>Certifies the short curves from the current native healing fixture.</summary>
    [Test]
    [Arguments("short-chain", 2)]
    [Arguments("single-terminal", 1)]
    [Arguments("closed-wire", 1)]
    public async Task Should_exclude_certified_short_edges_from_non_degenerate_length_statistics(string name, int candidates)
    {
        // Fixed-pin healing-topology captures list edges [0, 1], [0] and [0] before any edits.
        var body = HealingTopologyCases.Create(name);
        var source = BrepConverter.ToRecordWithRadialUses(body);
        var normalized = BrepOperations.NormalizeHealingTolerances(source);
        var analysis = normalized.Analysis;
        var flagged = analysis.Edges.Where(edge => (edge.Findings & BrepHealingFindings.DegenerateEdge) != 0)
            .Select(edge => edge.Edge.Index);
        await Assert.That(flagged.SequenceEqual(Enumerable.Range(0, candidates))).IsTrue();
        await Assert.That(analysis.MeasuredNondegenerateEdgeCount).IsEqualTo(body.Edges.Length - candidates);
        await Assert.That(analysis.EdgeLengths.Sum()).IsEqualTo((long)body.Edges.Length);
    }

    /// <summary>Preserves an authored face zone in the portable operation and through a scaled snapshot.</summary>
    [Test]
    public async Task Should_round_trip_face_zones_and_keep_snapshot_order()
    {
        var body = CreateFixture("small-box");
        var source = BrepConverter.ToRecordWithRadialUses(body);
        var sourceCopy = BrepConverter.ToKernel(source);
        await Assert.That(sourceCopy.Faces.ToArray().All(face => face.Tolerance == 3e-6)).IsTrue();
        var scale = sourceCopy.Scale(new(2, 2, 2));
        await Assert.That(scale.Faces[0].Tolerance).IsEqualTo(6e-6).Within(1e-12);

        var normalized = BrepOperations.NormalizeHealingTolerances(source);
        var restoredRecord = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(normalized.Body))!;
        var restored = BrepConverter.ToKernel(restoredRecord, validateTopology: true);
        await Assert.That(normalized.Body.Faces.All(face => face.Tolerance == 1e-6)).IsTrue();
        await Assert.That(restored.Tolerance).IsEqualTo(1e-6);
        await Assert.That(restored.Faces.ToArray().All(face => face.Tolerance == 1e-6)).IsTrue();
        await Assert.That(source.Faces.All(face => face.Tolerance == 3e-6)).IsTrue();
        await Assert.That(BrepOperations.AnalyzeHealing(source).Faces.SequenceEqual(normalized.Analysis.Faces)).IsTrue();

        var invalid = source with { Faces = source.Faces.SetItem(0, source.Faces[0] with { Tolerance = -1 }) };
        await Assert.That(() => BrepConverter.ToKernel(invalid)).Throws<ArgumentException>();
        await Assert.That(() => body.NormalizeHealingTolerances(new(canceled: true))).Throws<OperationCanceledException>();
    }

    private static int Count(BrepHealingFindings[] values, BrepHealingFindings flag) => values.Count(value => (value & flag) != 0);

    private static async Task CompareSequence(IEnumerable<double> actual, double[] expected, string label)
    {
        var values = actual.ToArray();
        await Assert.That(values.Length).IsEqualTo(expected.Length).Because(label);
        for (var i = 0; i < values.Length; i++)
            await Assert.That(values[i]).IsEqualTo(expected[i]).Within(1e-10).Because($"{label}, index {i}");
    }

    private static Brep CreateFixture(string name)
    {
        if (name == "wire")
        {
            Point3d a = default, b = new(2, 0, 0);
            return new([new BrepVertex(new(0, 0, .004)) { Tolerance = 1e-5 }, new BrepVertex(b) { Tolerance = 1e-5 }],
                [new BrepEdge(new LineSegment3d(a, b), new(0, 1), new(0), new(1)) { Tolerance = 1e-5 }],
                [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        }

        var dimensions = name switch
        {
            "box" => new Vector3d(2, 3, 4),
            "small-box" => new Vector3d(.12, .24, .3),
            "large-box" => new Vector3d(600, 900, 1200),
            _ => new Vector3d(1, 1, 1),
        };
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, dimensions.X, dimensions.Y, dimensions.Z);
        var baseline = name == "small-box" ? 3e-6 : 1e-5;
        var edges = body.Edges.ToArray().Select(edge => edge with { Tolerance = baseline }).ToArray();
        var vertices = body.Vertices.ToArray().Select(vertex => vertex with { Tolerance = baseline }).ToArray();
        var faces = body.Faces.ToArray().Select(face => face.WithTolerance(baseline)).ToArray();
        if (name == "box")
        {
            faces[0] = faces[0].WithTolerance(2e-4);
            faces[1] = faces[1].WithTolerance(1e-6);
            edges[0] = edges[0] with { Tolerance = 3e-4 };
            edges[1] = edges[1] with { Tolerance = 2e-6 };
            vertices[0] = vertices[0] with { Tolerance = 4e-4 };
            vertices[1] = vertices[1] with { Tolerance = 3e-6 };
        }
        if (name == "loose-vertex")
            vertices[0] = vertices[0] with { Point = new(0, 0, .004) };
        if (name is "lifted-edge" or "edge-limit" or "degenerate-edge")
        {
            var index = Array.FindIndex(edges, edge =>
                edge.StartVertex is { Index: 0 } && edge.EndVertex is { Index: 1 } ||
                edge.StartVertex is { Index: 1 } && edge.EndVertex is { Index: 0 });
            var edge = edges[index];
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            var shift = name == "lifted-edge" ? -.004 : -.0097;
            var curve = name == "degenerate-edge" ? new LineSegment3d(a, a.Along(b.OffsetFrom(a), 1e-7)) :
                new LineSegment3d(a with { Z = a.Z + shift }, b with { Z = b.Z + shift });
            edges[index] = edge with { Curve = curve, Interval = new(0, 1) };
        }
        return new(vertices, edges, body.Loops.ToArray(), faces, body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
    }
}
