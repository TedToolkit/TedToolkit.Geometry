// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two default-seam cases in solidcore-ops/tests/boolean.rs::two_cylinders_overlapping_a_hair_past_the_contact_tolerance_join_as_one_solid.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanParallelCylinderDefaultSeamCapTests
{
    private const double FirstX = 26;
    private const double Radius = 5;
    private const double Bottom = -30;
    private const double Height = 60;
    private const double Tolerance = 1e-5;

    /// <summary>Classifies each four-arc lens as shared and leaves the neighboring cap fragments outside.</summary>
    [Test]
    [Arguments(1.01e-5)]
    [Arguments(1.2e-5)]
    public async Task Should_pair_the_four_arc_cap_lenses_across_the_default_seam(double overlap)
    {
        var first = Cylinder(FirstX);
        var second = Cylinder(FirstX + 2 * Radius - overlap);
        var discovery = ProtoTopologyManager.IntersectBodyFaces(first, second, Tolerance, applyBooleanStripRules: true);
        var graph = discovery.Topology;
        await Assert.That(discovery.Edges.Length).IsEqualTo(10);
        await Assert.That(discovery.CoincidentFaces.Length).IsEqualTo(2);

        var classified = Brep.ClassifyBooleanFaces(discovery, Tolerance);
        foreach (var relation in discovery.CoincidentFaces)
        {
            var arcs = graph.GetCoincidentEdges(relation).ToArray();
            await Assert.That(arcs.Length).IsEqualTo(4);
            await Assert.That(arcs.Distinct().Count()).IsEqualTo(4);

            var firstCap = graph.GetCoincidentFace(relation, first: true).Face;
            var secondCap = graph.GetCoincidentFace(relation, first: false).Face;
            var (firstLens, firstOutside) = FindLens(classified.First, firstCap, isSecond: false, arcs);
            var (secondLens, secondOutside) = FindLens(classified.Second, secondCap, isSecond: true, arcs);

            await Assert.That(graph.HasMatchedBooleanCapLens(arcs, classified.First.Imprint, firstLens,
                classified.Second.Imprint, secondLens, sourceIsSecond: false, default)).IsTrue();
            await Assert.That(graph.HasMatchedBooleanCapLens(arcs, classified.Second.Imprint, secondLens,
                classified.First.Imprint, firstLens, sourceIsSecond: true, default)).IsTrue();
            await Assert.That(graph.HasMatchedBooleanCapLens(arcs, classified.First.Imprint, firstLens,
                classified.Second.Imprint, secondOutside, sourceIsSecond: false, default)).IsFalse();
            await Assert.That(graph.HasMatchedBooleanCapLens([arcs[0], arcs[0], arcs[2], arcs[3]], classified.First.Imprint,
                firstLens, classified.Second.Imprint, secondLens, sourceIsSecond: false, default)).IsFalse();

            await Assert.That(classified.First.Locations[firstLens.Index]).IsEqualTo(BooleanFaceLocation.SameBoundary);
            await Assert.That(classified.Second.Locations[secondLens.Index]).IsEqualTo(BooleanFaceLocation.SameBoundary);
            await Assert.That(classified.First.Locations[firstOutside.Index]).IsEqualTo(BooleanFaceLocation.Outside);
            await Assert.That(classified.Second.Locations[secondOutside.Index]).IsEqualTo(BooleanFaceLocation.Outside);

            var arc = graph.GetEdge(arcs[0]);
            var height = arc.Curve.Evaluate(arc.Interval.Midpoint).Z < 0 ? Bottom : Bottom + Height;
            var center = new Point3d(FirstX + Radius - overlap / 2, 0, height);
            await CheckLensCenter(classified.First.Body, firstLens, center);
            await CheckLensCenter(classified.Second.Body, secondLens, center);
        }
    }

    private static (BrepFaceId Lens, BrepFaceId Outside) FindLens(BooleanFragmentBody side, BrepFaceId cap, bool isSecond,
        ProtoEdgeId[] arcs)
    {
        var mapped = arcs.Select(id => side.Imprint.Edges[(id, isSecond)]).ToHashSet();
        var descendants = side.Imprint.FaceDescendants[cap];
        if (mapped.Count != arcs.Length || descendants.Length != 2)
            throw new InvalidOperationException("The cap must have two descendants and four independently imprinted section edges.");

        var lens = descendants.Single(face => mapped.SetEquals(side.Body.GetFaceEdgeIds(face).ToArray()));
        var outside = descendants.Single(face => face != lens);
        return (lens, outside);
    }

    private static async Task CheckLensCenter(Brep body, BrepFaceId face, Point3d center)
    {
        await Assert.That(body.TryGetFaceParametersAtPoint(face, center, 1e-8, out var uv)).IsTrue();
        await Assert.That(body.ClassifyFaceUv(face, uv, tolerance: 0).Location).IsEqualTo(BrepFacePointLocation.Interior);
    }

    private static Brep Cylinder(double x)
    {
        var frame = Frame3d.Identity.Translate(new(x, 0, Bottom));
        var body = BrepPrimitives.CreateCylinder(frame, Radius, Height);
        return BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true);
    }
}
