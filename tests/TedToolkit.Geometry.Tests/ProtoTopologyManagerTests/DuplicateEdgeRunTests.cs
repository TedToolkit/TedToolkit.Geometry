// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the classified face-pair rule in boolean/topology_intersector/duplicate_edge_run.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class DuplicateEdgeRunTests
{
    private const double Tolerance = 1e-5;
    private static readonly BrepFaceId Face = new(0);

    /// <summary>Removes only the duplicate interval whose endpoints and traces are already owned on both faces.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    public async Task Should_publish_only_required_sections_and_boundary_contacts(bool peerHasNewEdgeContact, bool reverseWhole)
    {
        var first = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new(0, 0, 4, 2));
        var second = Peer(peerHasNewEdgeContact);
        Point3d[] wholePoints = reverseWhole ? [new(4, 0, 0), new(0, 0, 0)] : [new(0, 0, 0), new(4, 0, 0)];
        var whole = new BSplineCurve(1, wholePoints, [-2, -2, 2, 2]);
        var branch = new BSplineCurve(1, [new(2, 0, 0), new(4, 0, 0), new(3, 1, 0)], [7, 7, 8, 9, 9]);

        var wholeOnFirst = Trace(first, whole);
        var branchOnFirst = Trace(first, branch);
        var wholeOnSecond = Trace(second, whole);
        var branchOnSecond = Trace(second, branch);
        var firstWhole = first.ClassifyFaceCurve(Face, wholeOnFirst.Trace, Tolerance).Intervals.ToArray().Single();
        var firstBranch = first.ClassifyFaceCurve(Face, branchOnFirst.Trace, Tolerance).Intervals.ToArray();
        await Assert.That(firstBranch.Length).IsEqualTo(2);
        await Assert.That(firstWhole.Start.Classification.Location).IsEqualTo(BrepFacePointLocation.Vertex);
        await Assert.That(firstWhole.End.Classification.Location).IsEqualTo(BrepFacePointLocation.Vertex);
        var authored = firstWhole.Midpoint.Classification.Edge;
        await Assert.That(authored.HasValue).IsTrue();
        await Assert.That(firstBranch[0].Start.Classification.Edge).IsEqualTo(authored);
        await Assert.That(firstBranch[0].Midpoint.Classification.Edge).IsEqualTo(authored);
        await Assert.That(firstBranch[0].End.Classification.Location).IsEqualTo(BrepFacePointLocation.Vertex);
        await Assert.That(firstBranch[1].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);

        var peerWhole = second.ClassifyFaceCurve(Face, wholeOnSecond.Trace, Tolerance).Intervals.ToArray().Single();
        var peerBranch = second.ClassifyFaceCurve(Face, branchOnSecond.Trace, Tolerance).Intervals.ToArray();
        await Assert.That(peerBranch.Length).IsEqualTo(2);
        var mateEnd = (reverseWhole ? peerWhole.Start : peerWhole.End).Classification;
        await Assert.That(peerBranch[0].End.Classification.Edge).IsEqualTo(mateEnd.Edge);
        await Assert.That(peerBranch[0].End.Classification.Vertex).IsEqualTo(mateEnd.Vertex);
        if (peerHasNewEdgeContact)
        {
            var edge = peerBranch[0].Start.Classification.Edge;
            await Assert.That(edge.HasValue).IsTrue();
            await Assert.That(edge).IsEqualTo(peerWhole.Start.Classification.Edge);
            await Assert.That(peerWhole.End.Classification.Location).IsEqualTo(BrepFacePointLocation.Vertex);
            await Assert.That(branchOnSecond.Trace.Evaluate(7).OffsetFrom(new(2, 0, 0)).Length).IsLessThan(1e-12);
        }
        else
        {
            await Assert.That(peerBranch[0].Start.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);
            await Assert.That(mateEnd.Location).IsEqualTo(BrepFacePointLocation.Edge);
        }

        var graph = new ProtoTopologyManager(.01, Tolerance);
        var result = graph.RelateFaceIntersectionRuns([
            (whole, wholeOnFirst, wholeOnSecond),
            (branch, branchOnFirst, branchOnSecond),
        ], Tolerance);
        await Assert.That(result.Edges.Length).IsEqualTo(peerHasNewEdgeContact ? 3 : 2);
        await Assert.That(result.IsolatedVertices.IsEmpty).IsTrue();
        await Assert.That(graph.VertexIds.Length).IsEqualTo(peerHasNewEdgeContact ? 4 : 3);
        var edges = result.Edges.ToArray().Select(graph.GetEdge).ToArray();
        var retainedWhole = edges.Single(edge => ReferenceEquals(edge.Curve, whole));
        var retainedBranch = edges.Single(edge => edge.Interval == new ParameterInterval(8, 9));
        await Assert.That(retainedWhole.Interval).IsEqualTo(new ParameterInterval(-2, 2));
        await Assert.That(ReferenceEquals(retainedBranch.Curve, branch)).IsTrue();
        await Assert.That(retainedBranch.Start).IsEqualTo(reverseWhole ? retainedWhole.Start : retainedWhole.End);
        var station = graph.VertexIds.ToArray().Where(vertex => graph.GetVertex(vertex).Position.OffsetFrom(new(2, 0, 0)).Length <= 1e-12).ToArray();
        await Assert.That(station.Length).IsEqualTo(peerHasNewEdgeContact ? 1 : 0);
        if (peerHasNewEdgeContact)
        {
            var partial = edges.Single(edge => edge.Interval == new ParameterInterval(7, 8));
            await Assert.That(partial.Start).IsEqualTo(station.Single());
            await Assert.That(partial.End).IsEqualTo(retainedBranch.Start);
            await Assert.That(graph.GetDefinitions(station.Single()).ToArray().Any(definition =>
                definition.Second?.Witness.Edge == peerBranch[0].Start.Classification.Edge)).IsTrue();
        }

        foreach (var edge in edges)
        {
            var definition = edge.Definition!.Value;
            var t = edge.Interval.Evaluate(.37);
            var guide = edge.Curve.Evaluate(t);
            var a = definition.FirstTrim!.Evaluate(t);
            var b = definition.SecondTrim!.Evaluate(t);
            await Assert.That(first.GetFace(Face).Surface.Evaluate(a.X, a.Y).OffsetFrom(guide).Length).IsLessThan(1e-12);
            await Assert.That(second.GetFace(Face).Surface.Evaluate(b.X, b.Y).OffsetFrom(guide).Length).IsLessThan(1e-12);
        }
    }

    private static ProtoFaceTrace Trace(Brep body, BSplineCurve coordinates) =>
        new(body, Face, new(body.GetFace(Face).Surface, coordinates));

    private static Brep Peer(bool boundary)
    {
        // S(x,y) = (x,y,y(x+y-4)). Its two exact intersections with z=0
        // meet at (4,0,0), where the second trace leaves the authored edge.
        var low = boundary ? 0 : -1;
        var middle = (low + 3) / 2d;
        var surface = new BSplineSurface(1, 2, [
            new(-1, low, boundary ? 0 : 6), new(-1, middle, boundary ? -7.5 : -8), new(-1, 3, -6),
            new(4, low, boundary ? 0 : 1), new(4, middle, boundary ? 0 : -3), new(4, 3, 9),
        ], [-1, -1, 4, 4], [low, low, low, 3, 3, 3]);
        return BrepPrimitives.CreateRectangularSplineSheet(surface, null);
    }
}
