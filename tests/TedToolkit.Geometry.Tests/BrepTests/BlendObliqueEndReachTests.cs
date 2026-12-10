// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the SolidCore fillet executive's trace_reach.rs fixtures.

namespace TedToolkit.Geometry.Tests;

internal sealed class BlendObliqueEndReachTests
{
    /// <summary>Orthogonal side edges do not project past a guide end on the pinned box.</summary>
    [Test]
    public async Task Should_measure_zero_reach_at_orthogonal_box_ends()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var guide = FindEdge(box, new(0, 10, 30));

        await Assert.That(box.TryGetBlendObliqueEndReach(guide, 1, 1, out var reach)).IsTrue();
        await Assert.That(reach).IsEqualTo(0);
    }

    /// <summary>Measures the pinned obtuse end, including when the default chart has room for the reach.</summary>
    [Test]
    [Arguments(1d)]
    [Arguments(.2)]
    public async Task Should_project_the_oblique_prism_side_past_the_guide(double radius)
    {
        var bar = Sweep([new(-24, 40, 0), new(0, 3, 0), new(3, 0, 0), new(45, 0, 0), new(45, 40, 0)]);
        var guide = FindEdge(bar, new(1.5, 1.5, 50));

        await Assert.That(bar.TryGetBlendObliqueEndReach(guide, radius, radius, out var reach)).IsTrue();
        await Assert.That(reach).IsEqualTo(2 * radius * (61d / 13) + radius).Within(1e-6);
    }

    /// <summary>Replays the pinned shallow and tangent prisms and verifies the lower limit on the slope sine.</summary>
    [Test]
    [Arguments(.5)]
    [Arguments(.01)]
    [Arguments(0d)]
    public async Task Should_keep_shallow_reach_finite_and_skip_tangent_continuations(double angleDegrees)
    {
        var angle = angleDegrees * Math.PI / 180;
        var (sine, cosine) = Math.SinCos(angle);
        var bar = Sweep([new(-10 * cosine, 10 * sine, 0), default, new(4, 0, 0), new(4, 20, 0), new(-10, 20, 0)]);
        var guide = FindEdge(bar, new(2, 0, 50));
        var expected = angleDegrees == 0 ? 0 : 2 * cosine / Math.Max(sine, .001) + 1;

        await Assert.That(bar.TryGetBlendObliqueEndReach(guide, 1, 1, out var reach)).IsTrue();
        await Assert.That(reach).IsEqualTo(expected).Within(1e-3);
    }

    /// <summary>Ignores a backward-oblique edge sharing the endpoint and none of the guide faces.</summary>
    [Test]
    public async Task Should_ignore_a_wire_incident_at_the_guide_endpoint()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var guide = FindEdge(box, new(0, 10, 30));
        var start = box.GetEdge(guide).StartVertex!.Value;
        var end = box.GetEdge(guide).EndVertex!.Value;
        var point = box.GetVertex(start).Point;
        var other = box.GetVertex(end).Point;
        var wireEnd = new Point3d(point.X - 1, point.Y - Math.Sign(other.Y - point.Y), point.Z);
        var wire = new BrepEdge(new LineSegment3d(point, wireEnd), new(0, 1), start, new BrepVertexId(box.Vertices.Length));
        var body = new Brep([.. box.Vertices, new BrepVertex(wireEnd)], [.. box.Edges, wire],
            box.Loops.ToArray(), box.Faces.ToArray(), box.Shells.ToArray(), box.Regions.ToArray());

        var wireId = new BrepEdgeId(box.Edges.Length);
        await Assert.That(body.GetRadialEdgeUses(wireId).IsEmpty).IsTrue();
        await Assert.That(body.TryGetBlendObliqueEndReach(wireId, 1, 1, out var wireReach)).IsFalse();
        await Assert.That(wireReach).IsEqualTo(0);
        await Assert.That(body.TryGetBlendObliqueEndReach(guide, 1, 1, out var reach)).IsTrue();
        await Assert.That(reach).IsEqualTo(0);
    }

    /// <summary>Uses the span toward larger parameters at either end of the authored guide interval.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_read_the_increasing_side_at_an_interior_end_knot(bool atStart)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var guide = FindEdge(box, new(0, 10, 30));
        var edge = box.GetEdge(guide);
        var start = box.GetVertex(edge.StartVertex!.Value).Point;
        var end = box.GetVertex(edge.EndVertex!.Value).Point;
        var (low, high) = (edge.Interval.Min, edge.Interval.Max);
        var direction = Math.Sign(end.Y - start.Y);
        var before = start.Along(new(-1, direction, 0), -1);
        var after = end.Along(new(1, direction, 0), 1);
        var kink = atStart
            ? new BSplineCurve(1, [before, start, end], [low - 1, low - 1, low, high, high])
            : new BSplineCurve(1, [start, end, after], [low, low, high, high + 1, high + 1]);
        var edges = box.Edges.ToArray();
        edges[guide.Index] = edge with { Curve = kink };
        var body = new Brep(box.Vertices.ToArray(), edges, box.Loops.ToArray(), box.Faces.ToArray(),
            box.Shells.ToArray(), box.Regions.ToArray());

        var parameter = atStart ? low : high;
        var sense = atStart ? 1d : -1d;
        var smaller = kink.EvaluateJet(parameter, SplineKnotSide.Left).FirstDerivative.Scale(sense);
        var larger = kink.EvaluateJet(parameter, SplineKnotSide.Right).FirstDerivative.Scale(sense);
        var alongSide = new Vector3d(1, 0, 0);
        var oblique = atStart ? smaller : larger;
        var orthogonal = atStart ? larger : smaller;
        await Assert.That(orthogonal.Dot(alongSide)).IsEqualTo(0);
        await Assert.That(2 * -oblique.Dot(alongSide) / oblique.Cross(alongSide).Length + 1).IsEqualTo(3).Within(1e-12);
        await Assert.That(body.TryGetBlendObliqueEndReach(guide, 1, 1, out var reach)).IsTrue();
        await Assert.That(reach).IsEqualTo(atStart ? 0 : 3).Within(1e-12);
    }

    private static Brep Sweep(Point3d[] profile)
    {
        var edges = new BSplineCurve[profile.Length];
        for (var i = 0; i < edges.Length; i++)
            edges[i] = new LineSegment3d(profile[i], profile[(i + 1) % profile.Length]).ToBSplineCurve();
        return BrepPrimitives.CreateLinearSweep(edges, new(0, 0, 1), 50);
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d midpoint) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length < 1e-8;
        });
}
