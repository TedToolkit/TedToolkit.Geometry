using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class RepairMissingFaceSeamsTests
{
    /// <summary>Compares the missing-seam face pass with the native healer, including the new spatial joints.</summary>
    [Test]
    [Arguments("planar")]
    [Arguments("crossed-cylinder")]
    [Arguments("crossed-hole")]
    [Arguments("crossed-v")]
    [Arguments("near-miss")]
    [Arguments("clear")]
    [Arguments("torus-both")]
    public async Task Should_partition_missing_seams_like_the_native_healer(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("healing_seams", "TEDTOOLKIT_HEALING_SEAMS_REFERENCE");
        var source = RelocateProblemFaceSeamsTests.Create(name);
        var face = new BrepFaceId(0);
        var expected = observations[$"{name}-face-split"];
        var reported = source.RepairMissingFaceSeams();
        var body = reported.Body;
        var added = (int)expected[0] - source.Faces.Length;
        await Assert.That(ReferenceEquals(source, body)).IsEqualTo(added == 0);
        await Assert.That(reported.Attempts.Length).IsEqualTo(added == 0 ? 0 : 1);
        await HealingTopologyCases.CompareNumbers([body.Faces.Length, body.Edges.Length, body.Vertices.Length], expected,
            "native face partition topology");
        var findings = body.CheckFaceSeams(face);
        await HealingTopologyCases.CompareNumbers([(double)findings.Crossed, (double)findings.Missing, (double)findings.NearMiss],
            observations[$"{name}-post-faces"], "native findings after partition");

        var portable = BrepConverter.ToRecordWithRadialUses(source);
        var exchange = BrepOperations.RepairMissingFaceSeams(portable);
        if (added == 0)
        {
            await Assert.That(ReferenceEquals(exchange.Body, portable)).IsTrue();
            return;
        }

        await Assert.That(reported.Attempts[0].Face).IsEqualTo(face);
        await Assert.That(reported.Attempts[0].Missing).IsEqualTo((SurfaceSeamDirections)(int)observations[$"{name}-before"][1]);
        await Assert.That(reported.Attempts[0].AddedFaces.Length).IsEqualTo(added);
        await Assert.That(reported.Attempts[0].AddedFaces.SequenceEqual(exchange.Attempts[0].AddedFaces)).IsTrue();
        await Assert.That(body.CheckTopology()).IsEmpty();
        exchange.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(exchange.Body, validateTopology: true);
        var points = observations[$"{name}-split-points"];
        await Assert.That(restored.Vertices.Length - source.Vertices.Length).IsEqualTo((int)points[0]);
        var joints = restored.Vertices[source.Vertices.Length..].ToArray();
        for (var i = 1; i < points.Length; i += 3)
        {
            var expectedPoint = new Point3d(points[i], points[i + 1], points[i + 2]);
            await Assert.That(joints.Count(vertex => vertex.Point.OffsetFrom(expectedPoint).Length < 1e-8)).IsEqualTo(1);
        }
        await Assert.That(restored.RepairMissingFaceSeams().Attempts).IsEmpty();
    }

    /// <summary>Checks reverse scheduling, independent patches, and cancellation across the batch.</summary>
    [Test]
    public async Task Should_repair_independent_faces_in_reverse_input_order()
    {
        var first = RelocateProblemFaceSeamsTests.Create("crossed-cylinder");
        var near = RelocateProblemFaceSeamsTests.Create("near-miss").Translate(new(25, 0, 0));
        var last = RelocateProblemFaceSeamsTests.Create("crossed-v").Translate(new(50, 0, 0));
        var source = BrepStitcher.Compose([first, near, last]);
        var result = source.RepairMissingFaceSeams();
        await Assert.That(result.Attempts.Select(attempt => attempt.Face.Index).ToArray()).IsEquivalentTo([2, 0]);
        await Assert.That(result.Attempts[0].Face.Index).IsEqualTo(2);
        await Assert.That(result.Attempts[0].AddedFaces[0].Index).IsEqualTo(3);
        await Assert.That(result.Attempts[1].AddedFaces[0].Index).IsEqualTo(4);
        await Assert.That(result.Body.CheckFaceSeams(new(1)).NearMiss).IsEqualTo(SurfaceSeamDirections.U);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await Assert.That(() => source.RepairMissingFaceSeams(new(canceled: true))).Throws<OperationCanceledException>();
    }
}
