using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ShortEdgeContractionTests
{
    /// <summary>Rejects an otherwise closed solid whose short edge exceeds its tolerance budget.</summary>
    [Test]
    [Arguments("hair", "single", true)]
    [Arguments("above", "above", false)]
    public async Task Should_check_spatial_edge_length_before_accepting_a_closed_solid(string record, string observation,
        bool isShort)
    {
        var (body, expected) = await ReadReference(record);
        var edge = new BrepEdgeId((int)expected[observation][0]);
        var geometry = body.CheckEdgeGeometry(edge);
        var solid = body.CheckOutwardSolid();

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(geometry.Issues.HasFlag(BrepEdgeGeometryIssues.ShorterThanTolerance)).IsEqualTo(isShort);
        await Assert.That(solid.Status == BrepSolidCheckStatus.EdgeShorterThanTolerance).IsEqualTo(isShort);
        if (isShort)
        {
            await Assert.That(solid.Edge).IsNotNull();
            var reported = body.CheckEdgeGeometry(solid.Edge!.Value);
            await Assert.That(reported.Issues.HasFlag(BrepEdgeGeometryIssues.ShorterThanTolerance)).IsTrue();
            await Assert.That(reported.ApproximateLength!.Value).IsEqualTo(geometry.ApproximateLength!.Value).Within(1e-12);
            await Assert.That(solid.Volume).IsNull();
        }
    }

    /// <summary>Matches SolidCore's stepped solid and the threshold on re-ended neighbors leaving their faces.</summary>
    [Test]
    [Arguments("hair", "single")]
    [Arguments("below", "below")]
    [Arguments("above", "above")]
    public async Task Should_match_native_single_contraction_and_neighbor_face_refusal(string record, string observation)
    {
        var (body, expected) = await ReadReference(record);
        var native = expected[observation];
        var edge = new BrepEdgeId((int)native[0]);
        var result = body.CollapseShortEdge(edge);

        await Assert.That(result.Body.Edges.Length).IsEqualTo((int)native[8]).Because(DescribeRefusal(result));
        await Assert.That(result.Body.Vertices.Length).IsEqualTo((int)native[9]);
        await Assert.That(result.Body.Faces.Length).IsEqualTo((int)native[10]);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        if (native[1] != 0)
        {
            var refusal = result.Refusals.Single();
            await Assert.That(result.Collapses).IsEmpty();
            await Assert.That(ReferenceEquals(result.Body, body)).IsTrue();
            await Assert.That(refusal.Kind).IsEqualTo(BrepShortEdgeRefusalKind.NeighborFace);
            await Assert.That(refusal.Bound!.Value).IsEqualTo(native[2]).Within(1e-10);
            return;
        }

        var collapse = result.Collapses.Single();
        await Assert.That(collapse.Edge).IsEqualTo(edge);
        await Assert.That(collapse.Survivor.Index).IsEqualTo((int)native[6]);
        await Assert.That(collapse.Removed.Index).IsEqualTo((int)native[7]);
        await Assert.That(collapse.EdgeDistanceBound).IsEqualTo(native[2]).Within(1e-10);
        await Assert.That(collapse.VertexMovementBound).IsEqualTo(native[3]).Within(1e-10);
        await Assert.That(collapse.ReendedEdges.Count).IsEqualTo((int)native[4]);
        await Assert.That(collapse.ReendedEdges.Max(item => item.FaceGapBound)).IsEqualTo(native[5]).Within(1e-10);
        await Assert.That(result.Refusals).IsEmpty();
        await Assert.That(result.Body.IsManifoldSolid).IsTrue();
    }

    /// <summary>Checks fixed cluster positions, output topology and tolerance preservation across a record round trip.</summary>
    [Test]
    public async Task Should_match_native_batch_contraction_and_round_trip_radial_order()
    {
        var (body, expected) = await ReadReference("hair");
        var native = expected["batch"];
        var targets = body.FindShortEdgeTargets();
        await Assert.That(targets.Count).IsEqualTo((int)native[0]);
        await Assert.That(targets.Values.Distinct().Count()).IsEqualTo(2);
        foreach (var (_, target) in targets)
        {
            await Assert.That(target.Y).IsEqualTo(5);
            await Assert.That(target.Z).IsEqualTo(10.00015).Within(1e-13);
        }
        var result = body.CollapseShortEdges();
        await Assert.That(result.Collapses.Count).IsEqualTo((int)native[1]).Because(DescribeRefusal(result));
        await Assert.That(result.Refusals.Count).IsEqualTo((int)native[2]);
        await Assert.That(result.Body.Edges.Length).IsEqualTo((int)native[3]);
        await Assert.That(result.Body.Vertices.Length).IsEqualTo((int)native[4]);
        await Assert.That(result.Body.Faces.Length).IsEqualTo((int)native[5]);
        await Assert.That(result.Collapses.Max(item => item.EdgeDistanceBound)).IsEqualTo(native[6]).Within(1e-10);
        await Assert.That(result.Collapses.Max(item => item.VertexMovementBound)).IsEqualTo(native[7]).Within(1e-10);
        await Assert.That(result.Body.GetLoop(result.Body.GetFace(new(2)).Loops[0]).TrimCount).IsEqualTo(2);
        foreach (var collapse in result.Collapses)
        {
            await Assert.That(collapse.Target).IsEqualTo(targets[collapse.Survivor]);
            await Assert.That(result.Body.Vertices.ToArray().Count(vertex => vertex.Point == collapse.Target)).IsEqualTo(1);
        }
        await Assert.That(result.Body.Tolerance).IsEqualTo(body.Tolerance);
        await Assert.That(result.Body.Edges.ToArray().All(edge => edge.Tolerance == 1e-3)).IsTrue();
        await Assert.That(result.Body.Vertices.ToArray().All(vertex => vertex.Tolerance == 1e-3)).IsTrue();

        var portable = BrepConverter.ToRecordWithRadialUses(result.Body);
        BrepConverter.ValidateRecord(portable);
        var restored = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        await Assert.That(restored.CheckTopology()).IsEmpty();
        for (var i = 0; i < result.Body.Edges.Length; i++)
            await Assert.That(restored.GetRadialEdgeUses(new(i)).ToArray())
                .IsEquivalentTo(result.Body.GetRadialEdgeUses(new(i)).ToArray());
    }

    /// <summary>Rejects a requested contraction when the whole curve extends beyond its tolerance.</summary>
    [Test]
    public async Task Should_keep_the_body_when_the_curve_enclosure_is_too_long()
    {
        var (body, expected) = await ReadReference("hair");
        var result = body.CollapseShortEdge(new(0));
        var refusal = result.Refusals.Single();
        await Assert.That(ReferenceEquals(result.Body, body)).IsTrue();
        await Assert.That(result.Collapses).IsEmpty();
        await Assert.That(refusal.Kind).IsEqualTo(BrepShortEdgeRefusalKind.TooLong);
        await Assert.That(refusal.Bound!.Value).IsEqualTo(expected["long"][0]).Within(1e-10);
    }

    private static string DescribeRefusal(BrepShortEdgeResult result) => string.Join(", ", result.Refusals);

    private static async Task<(Brep Body, IReadOnlyDictionary<string, double[]> Observations)> ReadReference(string name)
    {
        var (record, observations) = await SolidCoreReference.ReadRecord(
            "short_edge_contraction", "TEDTOOLKIT_SHORT_EDGE_CONTRACTION_REFERENCE", $"{name}-record");
        return (BrepConverter.ToKernel(SolidCoreBrepReference.Read(record), validateTopology: true), observations);
    }
}
