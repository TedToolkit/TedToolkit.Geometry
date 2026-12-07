using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class BoundaryHealingSplitTests
{
    /// <summary>Matches the native pole witness, child intervals, and vertices-only topology edit.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    public async Task Should_split_an_edge_at_an_unmarked_natural_pole(int index)
    {
        var reference = await SolidCoreReference.ReadObservations("healing_seams", "TEDTOOLKIT_HEALING_SEAMS_REFERENCE");
        var name = $"pole-{index}";
        var source = BrepFacePoleValidationTests.MakeFace(index);
        var report = source.RepairCrossedBoundaryPoles();
        var expected = reference[$"{name}-crossing"];
        await Assert.That(report.Attempts.Length).IsEqualTo((int)expected[0]);
        await CompareSplitBody(source, report.Body, reference[$"{name}-edge-split"], reference[$"{name}-edge-split-points"]);
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var exchange = BrepOperations.RepairCrossedBoundaryPoles(record);
        if (expected[0] == 0)
        {
            await Assert.That(ReferenceEquals(source, report.Body)).IsTrue();
            await Assert.That(ReferenceEquals(record, exchange.Body)).IsTrue();
            return;
        }

        var attempt = report.Attempts[0];
        await Assert.That(attempt.Edge.Index).IsEqualTo((int)expected[1]);
        await Assert.That(attempt.Parameter).IsEqualTo(expected[2]).Within(1e-10);
        var lower = report.Body.GetEdge(attempt.Edge);
        var upper = report.Body.GetEdge(attempt.AddedEdge!.Value);
        await Assert.That(lower.Interval.Max).IsEqualTo(attempt.Parameter);
        await Assert.That(upper.Interval.Min).IsEqualTo(attempt.Parameter);
        await Assert.That(lower.EndVertex).IsEqualTo(attempt.Vertex);
        await Assert.That(upper.StartVertex).IsEqualTo(attempt.Vertex);
        exchange.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(exchange.Body, validateTopology: true);
        await Assert.That(restored.CheckFacePoles(new(0)).Single().Vertex).IsEqualTo(attempt.Vertex);
        await Assert.That(restored.RepairCrossedBoundaryPoles().Attempts).IsEmpty();
    }

    /// <summary>Matches the native seam splits and the point loop at an interior torus seam corner.</summary>
    [Test]
    [Arguments("planar")]
    [Arguments("crossed-cylinder")]
    [Arguments("crossed-hole")]
    [Arguments("crossed-v")]
    [Arguments("near-miss")]
    [Arguments("clear")]
    [Arguments("torus-both")]
    public async Task Should_separate_boundary_crossings_from_missing_face_seams(string name)
    {
        var reference = await SolidCoreReference.ReadObservations("healing_seams", "TEDTOOLKIT_HEALING_SEAMS_REFERENCE");
        var source = RelocateProblemFaceSeamsTests.Create(name);
        var report = source.RepairCrossedBoundarySeams();
        var face = new BrepFaceId(0);
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var exchange = BrepOperations.RepairCrossedBoundarySeams(record);
        var expected = reference[$"{name}-edge-split"];
        var addedEdges = (int)expected[1] - source.Edges.Length;
        var addedVertices = (int)expected[2] - source.Vertices.Length;
        await Assert.That(report.Attempts.Length).IsEqualTo(addedEdges == 0 ? 0 : 1);
        await CompareSplitBody(source, report.Body, expected, reference[$"{name}-edge-split-points"]);
        var check = report.Attempts.IsEmpty ? report.Body.CheckFaceSeams(face) : report.Attempts[0].After;
        await HealingTopologyCases.CompareNumbers([(double)check.Crossed, (double)check.Missing, (double)check.NearMiss],
            reference[$"{name}-post-edges"], "post-split seam diagnosis");
        var pointLoops = report.Body.GetFace(face).Loops.ToArray().Count(id => report.Body.GetLoop(id).Vertex.HasValue);
        await Assert.That(pointLoops).IsEqualTo((int)reference[$"{name}-edge-split-anchors"][0]);
        if (addedEdges == 0)
        {
            await Assert.That(ReferenceEquals(source, report.Body)).IsTrue();
            await Assert.That(ReferenceEquals(record, exchange.Body)).IsTrue();
            return;
        }

        await Assert.That(report.Attempts[0].AddedEdges.Length).IsEqualTo(addedEdges);
        await Assert.That(report.Attempts[0].AddedVertices.Length).IsEqualTo(addedVertices);
        exchange.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(exchange.Body, validateTopology: true);
        await Assert.That(restored.RepairCrossedBoundarySeams().Attempts).IsEmpty();

        var partition = restored.RepairMissingFaceSeams().Body;
        await CompareSplitBody(source, partition, reference[$"{name}-staged-face-split"], reference[$"{name}-edge-split-points"]);
        check = partition.CheckFaceSeams(face);
        await HealingTopologyCases.CompareNumbers([(double)check.Crossed, (double)check.Missing, (double)check.NearMiss],
            reference[$"{name}-staged-final-flags"], "native staged final seam diagnosis");
        var retained = Enumerable.Range(0, restored.Vertices.Length).Count(i =>
            i < partition.Vertices.Length && restored.Vertices[i].Point == partition.Vertices[i].Point);
        await Assert.That(retained).IsEqualTo((int)reference[$"{name}-staged-retained-vertices"][0]);
        if (name == "torus-both")
        {
            var id = report.Attempts[0].AddedVertices[^1];
            await Assert.That(partition.Edges.ToArray().Count(edge => edge.StartVertex == id || edge.EndVertex == id)).IsEqualTo(4);
            await Assert.That(partition.Loops.ToArray().Any(loop => loop.Vertex == id)).IsFalse();
        }
    }

    /// <summary>Both passes honor cancellation before inspecting the topology.</summary>
    [Test]
    public async Task Should_cancel_either_boundary_pass()
    {
        var source = RelocateProblemFaceSeamsTests.Create("torus-both");
        var canceled = new CancellationToken(canceled: true);
        await Assert.That(() => source.RepairCrossedBoundarySeams(canceled)).Throws<OperationCanceledException>();
        await Assert.That(() => source.RepairCrossedBoundaryPoles(canceled)).Throws<OperationCanceledException>();
    }

    private static async Task CompareSplitBody(Brep source, Brep result, double[] counts, double[] points)
    {
        await HealingTopologyCases.CompareNumbers([result.Faces.Length, result.Edges.Length, result.Vertices.Length], counts,
            "native boundary split topology");
        var joints = result.Vertices[source.Vertices.Length..].ToArray();
        await Assert.That(joints.Length).IsEqualTo((int)points[0]);
        for (var i = 1; i < points.Length; i += 3)
        {
            var expected = new Point3d(points[i], points[i + 1], points[i + 2]);
            await Assert.That(joints.Count(vertex => vertex.Point.OffsetFrom(expected).Length < 1e-8)).IsEqualTo(1);
        }
        await Assert.That(result.CheckTopology()).IsEmpty();
    }
}
