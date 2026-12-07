using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class TwoEdgeSliverTests
{
    /// <summary>Compares removal of the squeezed riser and refusals for wide and unequal-tolerance sides.</summary>
    [Test]
    [Arguments("coincident")]
    [Arguments("bow-keep")]
    [Arguments("bow-drop")]
    [Arguments("larger-keep")]
    [Arguments("larger-drop")]
    public async Task Should_match_the_native_sliver_collapse_and_refusals(string scenario)
    {
        var (record, _) = await SolidCoreReference.ReadRecord("short_edge_contraction",
            "TEDTOOLKIT_SHORT_EDGE_CONTRACTION_REFERENCE", "hair-record");
        var expected = (await SolidCoreReference.ReadObservations("two_edge_sliver", "TEDTOOLKIT_TWO_EDGE_SLIVER_REFERENCE"))[scenario];
        var original = BrepConverter.ToKernel(SolidCoreBrepReference.Read(record), validateTopology: true);
        var contraction = original.CollapseShortEdges();
        var removedByContraction = contraction.Collapses.Select(item => item.Edge.Index).ToArray();
        var sourceEdges = Enumerable.Range(0, original.Edges.Length).Except(removedByContraction).ToArray();
        var keep = new BrepEdgeId(Array.IndexOf(sourceEdges, (int)expected[2]));
        var drop = new BrepEdgeId(Array.IndexOf(sourceEdges, (int)expected[3]));
        var body = contraction.Body;
        if (scenario != "coincident")
        {
            var side = scenario.EndsWith("keep", StringComparison.Ordinal) ? keep : drop;
            var edges = body.Edges.ToArray();
            var edge = edges[side.Index];
            if (scenario.StartsWith("bow", StringComparison.Ordinal))
            {
                var start = body.GetVertex(edge.StartVertex!.Value).Point;
                var end = body.GetVertex(edge.EndVertex!.Value).Point;
                var middle = new Point3d(double.Lerp(start.X, end.X, .5), double.Lerp(start.Y, end.Y, .5),
                    double.Lerp(start.Z, end.Z, .5) + 2.02e-3);
                edges[side.Index] = edge with { Curve = new BSplineCurve(2, [start, middle, end], [0, 0, 0, 1, 1, 1]) };
            }
            else
                edges[side.Index] = edge with { Tolerance = 2e-3 };
            var radial = Enumerable.Range(0, edges.Length).Select(body.GetAuthoredRadialUses).ToArray();
            body = new(body.Vertices.ToArray(), edges, body.Loops.ToArray(), body.Faces.ToArray(),
                body.Shells.ToArray(), body.Regions.ToArray(), radial, tolerance: body.Tolerance);
        }

        var result = body.CollapseCoincidentTwoEdgeFaces();
        await Assert.That(result.Body.Faces.Length).IsEqualTo((int)expected[4]).Because(string.Join(", ", result.Refusals));
        await Assert.That(result.Body.Edges.Length).IsEqualTo((int)expected[5]);
        await Assert.That(result.Body.Vertices.Length).IsEqualTo((int)expected[6]);
        if (expected[0] != 0)
        {
            var refusal = result.Refusals.Single();
            await Assert.That(ReferenceEquals(result.Body, body)).IsTrue();
            await Assert.That(refusal.Face).IsEqualTo(new BrepFaceId(2));
            await Assert.That(refusal.Kind).IsEqualTo(expected[0] == 1 ? BrepTwoEdgeFaceRefusalKind.NotCoincident :
                BrepTwoEdgeFaceRefusalKind.WouldGrowTolerance);
            if (expected[0] == 1)
            {
                // The kernels use different conservative hulls. The exact midpoint gap is 1.01e-3 model units.
                await Assert.That(expected[1]).IsGreaterThan(1e-3);
                await Assert.That(refusal.Bound!.Value).IsGreaterThanOrEqualTo(1.01e-3 * (1 - 1e-9));
            }
            await Assert.That(result.Collapses).IsEmpty();
            return;
        }

        var collapse = result.Collapses.Single();
        await Assert.That(collapse.Face).IsEqualTo(new BrepFaceId(2));
        await Assert.That(collapse.RetainedEdge).IsEqualTo(keep);
        await Assert.That(collapse.RemovedEdge).IsEqualTo(drop);
        await Assert.That(collapse.CoincidenceBound).IsEqualTo(expected[1]).Within(1e-10);
        await Assert.That(result.Refusals).IsEmpty();
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await Assert.That(result.Body.IsManifoldSolid).IsTrue();
        var repaired = BrepConverter.ToRecordWithRadialUses(result.Body);
        BrepConverter.ValidateRecord(repaired);
        var restored = BrepConverter.ToKernel(repaired, validateTopology: true);
        await Assert.That(restored.Edges.ToArray().Max(edge => edge.Tolerance)).IsEqualTo(expected[7]);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(8);
    }
}
