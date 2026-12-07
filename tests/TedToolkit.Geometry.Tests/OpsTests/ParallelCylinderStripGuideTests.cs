// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/boolean.rs::two_cylinders_overlapping_a_hair_past_the_contact_tolerance_join_as_one_solid.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ParallelCylinderStripGuideTests
{
    private const double Radius = 5;
    private const double Bottom = -30;
    private const double Top = 30;
    private const double FirstX = 26;
    private const double TangentX = 36;
    private const double SolidCraftSeam = .6131;
    private const double SectionTolerance = 1e-7;

    [Test]
    [Arguments(1.5e-5, 1e-5, false)]
    [Arguments(1.5e-5, 2e-5, true)]
    [Arguments(1.99e-5, 1e-5, true)]
    [Arguments(1.99e-5, 2e-5, false)]
    public async Task Should_publish_both_cap_arcs_and_still_reuse_the_same_spatial_run(double overlap, double tolerance, bool reversed)
    {
        var secondX = TangentX - overlap;
        var first = RoundTrip(Cylinder(FirstX, SolidCraftSeam));
        var second = RoundTrip(Cylinder(secondX, SolidCraftSeam));
        if (reversed)
            (first, second) = (second, first);
        var discovery = ProtoTopologyManager.IntersectBodyFaces(first, second, tolerance, applyBooleanStripRules: true);
        var graph = discovery.Topology;
        await Assert.That(discovery.Edges.Length).IsEqualTo(6);
        await Assert.That(discovery.CoincidentFaces.Length).IsEqualTo(2);
        await Assert.That(discovery.IsolatedVertices.IsEmpty).IsTrue();
        var sections = discovery.Edges.Select(id => (Id: id, Edge: graph.GetEdge(id))).ToArray();
        foreach (var cap in new[] { Bottom, Top })
        {
            var arcs = sections.Where(section => Math.Abs(section.Edge.Curve.Evaluate(section.Edge.Interval.Midpoint).Z - cap) <= SectionTolerance)
                .OrderBy(section => section.Edge.Curve.Evaluate(section.Edge.Interval.Midpoint).X).ToArray();
            await Assert.That(arcs.Length).IsEqualTo(2);
            var left = arcs[0].Edge;
            var right = arcs[1].Edge;
            await Assert.That(left.Curve.Evaluate(left.Interval.Midpoint).X).IsEqualTo(secondX - Radius).Within(SectionTolerance);
            await Assert.That(right.Curve.Evaluate(right.Interval.Midpoint).X).IsEqualTo(FirstX + Radius).Within(SectionTolerance);
            await Assert.That(left.OtherCurves.IsEmpty && right.OtherCurves.IsEmpty).IsTrue();
            await Assert.That(left.Start == right.Start && left.End == right.End || left.Start == right.End && left.End == right.Start)
                .IsTrue();
            var leftSources = left.Definition!.Value.Sources!.Value;
            var rightSources = right.Definition!.Value.Sources!.Value;
            await Assert.That(
                leftSources.First.IsOnFace && leftSources.Second.Witness.Edge.HasValue &&
                rightSources.First.Witness.Edge.HasValue && rightSources.Second.IsOnFace ||
                leftSources.First.Witness.Edge.HasValue && leftSources.Second.IsOnFace &&
                rightSources.First.IsOnFace && rightSources.Second.Witness.Edge.HasValue).IsTrue();

            foreach (var (id, edge) in arcs)
            {
                // Look up the reversed guide against the same authored source entities.
                var curve = ((BSplineCurve)edge.Curve).Extract(edge.Interval).Reverse();
                var sameRun = edge with { Curve = curve, Start = edge.End, End = edge.Start,
                    StartDefinition = edge.EndDefinition, EndDefinition = edge.StartDefinition };
                var found = graph.FindEdge(sameRun);
                await Assert.That(found.HasValue).IsTrue();
                await Assert.That(found.GetValueOrDefault()).IsEqualTo((id, true));
            }
        }
    }

    private static Brep Cylinder(double x, double seam)
    {
        var (sin, cos) = Math.SinCos(seam);
        if (!Frame3d.TryCreateOrthonormal(new(x, 0, Bottom), new(cos, sin, 0), new(-sin, cos, 0), out var frame))
            throw new InvalidOperationException("The source cylinder frame could not be represented.");
        return BrepPrimitives.CreateCylinder(frame, Radius, Top - Bottom);
    }

    private static Brep RoundTrip(Brep body) => BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true);
}
