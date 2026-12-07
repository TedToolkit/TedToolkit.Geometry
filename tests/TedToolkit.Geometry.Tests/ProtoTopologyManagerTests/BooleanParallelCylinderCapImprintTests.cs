// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the geometry of solidcore-ops/tests/boolean.rs::two_cylinders_overlapping_a_hair_past_the_contact_tolerance_join_as_one_solid.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanParallelCylinderCapImprintTests
{
    private const double Radius = 5;
    private const double Bottom = -30;
    private const double Top = 30;
    private const double FirstX = 26;
    private const double TangentX = 36;
    private const double Seam = .6131;

    /// <summary>Imprints the two reciprocal arcs as distinct runs and closes the overlap lens on both cap faces.</summary>
    [Test]
    [Arguments(1.99e-5, 2e-5, false)]
    [Arguments(1.5e-5, 2e-5, true)]
    [Arguments(1.99e-5, 1e-5, true)]
    public async Task Should_preserve_both_cap_rims_when_imprinting_a_narrow_lens(double overlap, double tolerance, bool swapped)
    {
        var first = Cylinder(FirstX);
        var second = Cylinder(TangentX - overlap);
        if (swapped)
            (first, second) = (second, first);
        var discovery = ProtoTopologyManager.IntersectBodyFaces(first, second, tolerance, applyBooleanStripRules: true);
        var graph = discovery.Topology;
        await Assert.That(discovery.Edges.Length).IsEqualTo(6);
        await Assert.That(discovery.CoincidentFaces.Length).IsEqualTo(2);

        var (firstImprint, secondImprint) = graph.ImprintFaceSections(discovery.First, discovery.Second,
            discovery.Edges.AsSpan(), trackProvenance: true);

        var heights = new HashSet<double>();
        foreach (var relation in discovery.CoincidentFaces)
        {
            var sections = graph.GetCoincidentEdges(relation).ToArray();
            await Assert.That(sections.Length).IsEqualTo(2);
            var arcs = sections.Select(id => (Id: id, Edge: graph.GetEdge(id)))
                .OrderBy(pair => pair.Edge.Curve.Evaluate(pair.Edge.Interval.Midpoint).X).ToArray();
            var middle = arcs[0].Edge.Curve.Evaluate(arcs[0].Edge.Interval.Midpoint);
            var height = middle.Z < 0 ? Bottom : Top;
            await Assert.That(heights.Add(height)).IsTrue();
            var center = new Point3d(FirstX + Radius - overlap / 2, 0, height);

            await VerifyCap(firstImprint, graph.GetCoincidentFace(relation, first: true).Face, isSecond: false, arcs, center);
            await VerifyCap(secondImprint, graph.GetCoincidentFace(relation, first: false).Face, isSecond: true, arcs, center);
        }
    }

    private static async Task VerifyCap(ProtoFaceSectionImprint imprint, BrepFaceId originalFace, bool isSecond,
        (ProtoEdgeId Id, ProtoEdge Edge)[] arcs, Point3d center)
    {
        var body = imprint.Body;
        var first = imprint.Edges[(arcs[0].Id, isSecond)];
        var second = imprint.Edges[(arcs[1].Id, isSecond)];
        await Assert.That(first).IsNotEqualTo(second);
        var descendants = imprint.FaceDescendants[originalFace];
        await Assert.That(descendants.Length).IsEqualTo(2);
        var lenses = descendants.Where(face =>
        {
            var boundary = body.GetFaceEdgeIds(face);
            return boundary.Length == 2 && boundary.Contains(first) && boundary.Contains(second);
        }).ToArray();
        await Assert.That(lenses.Length).IsEqualTo(1);
        var lens = lenses[0];
        await Assert.That(body.TryGetFaceParametersAtPoint(lens, center, 1e-8, out var uv)).IsTrue();
        await Assert.That(body.ClassifyFaceUv(lens, uv, tolerance: 0).Location).IsEqualTo(BrepFacePointLocation.Interior);

        var ownRims = 0;
        foreach (var (id, arc) in arcs)
        {
            var map = imprint.Edges[(id, isSecond)];
            var edge = body.GetEdge(map);
            var expected = arc.Curve.Evaluate(arc.Interval.Midpoint);
            var actual = edge.Curve.Evaluate(edge.Interval.Midpoint);
            await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-8);
            await Assert.That(actual.Z).IsEqualTo(center.Z).Within(1e-8);
            var sources = arc.Definition!.Value.Sources!.Value;
            var contact = isSecond ? sources.Second : sources.First;
            if (contact.Witness.Edge is { } rim)
            {
                ownRims++;
                await Assert.That(imprint.Edits!.GetEdgeSource(map.Index)).IsEqualTo(rim.Index);
            }
            else
            {
                await Assert.That(contact.IsOnFace).IsTrue();
            }
        }
        await Assert.That(ownRims).IsEqualTo(1);
    }

    private static Brep Cylinder(double x)
    {
        var (sin, cos) = Math.SinCos(Seam);
        if (!Frame3d.TryCreateOrthonormal(new(x, 0, Bottom), new(cos, sin, 0), new(-sin, cos, 0), out var frame))
            throw new InvalidOperationException("The cylinder frame could not be represented.");
        var body = BrepPrimitives.CreateCylinder(frame, Radius, Top - Bottom);
        return BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true);
    }
}
