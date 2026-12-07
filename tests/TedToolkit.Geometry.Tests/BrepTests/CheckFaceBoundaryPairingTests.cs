namespace TedToolkit.Geometry.Tests;

internal sealed class CheckFaceBoundaryPairingTests
{
    /// <summary>Compares the ordered survivor and partner IDs with the native face tests 32 and 33.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(11)]
    [Arguments(13)]
    [Arguments(14)]
    [Arguments(15)]
    [Arguments(16)]
    [Arguments(17)]
    [Arguments(18)]
    public async Task Should_match_the_ordered_native_pairs(int scenario)
    {
        var fixture = await CurvatureSampleReference.Read();
        var native = fixture[$"brep-face-boundary-pairing-{scenario}"];
        var body = BrepFaceLoopValidationTests.MakeFace(scenario);
        if (scenario == 16)
        {
            await Assert.That(body.GetEdge(new(8)).StartVertex).IsEqualTo(new BrepVertexId(8));
            await Assert.That(body.GetVertex(new(8)).Point).IsEqualTo(new Point3d(2, 5, 0));
        }

        var pairs = body.CheckFaceBoundaryPairing(new(0));

        var expectedVertexCount = (int)native[1];
        var expectedEdges = 2 + 2 * expectedVertexCount;
        await Assert.That(pairs.HasUnmeasuredEdges).IsFalse();
        await Assert.That(pairs.EdgePairs.Length == 0).IsEqualTo(native[0] != 0);
        await Assert.That(pairs.VertexPairs.Length).IsEqualTo(expectedVertexCount);
        await Assert.That(pairs.EdgePairs.Length).IsEqualTo((int)native[expectedEdges]);
        for (var i = 0; i < expectedVertexCount; i++)
        {
            await Assert.That(pairs.VertexPairs[i].Survivor.Index).IsEqualTo((int)native[2 + 2 * i]);
            await Assert.That(pairs.VertexPairs[i].Partner.Index).IsEqualTo((int)native[3 + 2 * i]);
        }
        for (var i = 0; i < pairs.EdgePairs.Length; i++)
        {
            await Assert.That(pairs.EdgePairs[i].Survivor.Index).IsEqualTo((int)native[expectedEdges + 1 + 2 * i]);
            await Assert.That(pairs.EdgePairs[i].Partner.Index).IsEqualTo((int)native[expectedEdges + 2 + 2 * i]);
        }
    }

    /// <summary>Checks that a partial overlap and endpoint-matched coincidence are independent findings.</summary>
    [Test]
    public async Task Should_keep_endpoint_pairing_separate_from_partial_overlaps()
    {
        var body = BrepFaceLoopValidationTests.MakeFace(11);
        await Assert.That(body.CheckFaceBoundaryPairing(new(0)).EdgePairs).IsEmpty();
        await Assert.That(body.CheckFaceBoundaryCoincidence(new(0)).OverlappingEdges)
            .IsEqualTo((new BrepEdgeId(6), new BrepEdgeId(8)));
    }

    /// <summary>Checks that a pre-canceled scan stops before reading the face boundary.</summary>
    [Test]
    public async Task Should_observe_cancellation()
    {
        var body = BrepFaceLoopValidationTests.MakeFace(0);
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => body.CheckFaceBoundaryPairing(new(0), cancellation.Token))
            .Throws<OperationCanceledException>();
    }
}
