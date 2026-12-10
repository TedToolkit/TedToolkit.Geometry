// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the constant oblique-end fixtures and shared WR-609 across formula.

namespace TedToolkit.Geometry.Tests;

internal sealed class ConstantBlendTraceReachTests
{
    /// <summary>Checks constant reaches on the box used by the pinned WR-609 shared across formula.</summary>
    [Test]
    [Arguments(1d)]
    [Arguments(30d)]
    public async Task Should_measure_the_requested_reach_on_orthogonal_supports(double radius)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var edge = FindEdge(box, new(0, 10, 30));

        await Assert.That(box.TryGetConstantBlendTraceReach(edge, radius, out var reach)).IsTrue();
        await Assert.That(reach.RailDistance).IsEqualTo(radius).Within(1e-12);
        await Assert.That(reach.AcrossEdge).IsEqualTo(3 * radius).Within(1e-12);
        await Assert.That(reach.AlongEdge).IsEqualTo(0);
    }

    /// <summary>Replays the constant-radius native along-edge result at the obtuse prism end.</summary>
    [Test]
    [Arguments(1d)]
    [Arguments(.2)]
    public async Task Should_use_the_derived_rail_distance_for_an_oblique_end(double radius)
    {
        Point3d[] profile = [new(-24, 40, 0), new(0, 3, 0), new(3, 0, 0), new(45, 0, 0), new(45, 40, 0)];
        var edges = profile.Select((point, i) => new LineSegment3d(point, profile[(i + 1) % profile.Length])
            .ToBSplineCurve()).ToArray();
        var bar = BrepPrimitives.CreateLinearSweep(edges, new(0, 0, 1), 50);
        var guide = FindEdge(bar, new(1.5, 1.5, 50));

        await Assert.That(bar.TryGetConstantBlendTraceReach(guide, radius, out var reach)).IsTrue();
        await Assert.That(reach.RailDistance).IsEqualTo(radius).Within(1e-12);
        await Assert.That(reach.AcrossEdge).IsEqualTo(3 * radius).Within(1e-12);
        await Assert.That(reach.AlongEdge).IsEqualTo(2 * radius * (61d / 13) + radius).Within(1e-6);
    }

    /// <summary>Checks the one-degree dihedral floor and independence from the supporting normals' senses.</summary>
    [Test]
    [Arguments(.5, 1d)]
    [Arguments(.5, -1d)]
    [Arguments(30d, 1d)]
    [Arguments(30d, -1d)]
    public async Task Should_measure_the_acute_support_angle_for_either_normal_sense(double degrees, double sense)
    {
        var (sine, cosine) = Math.SinCos(degrees * Math.PI / 180);
        var body = BrepRadialSectorTests.JoinedSheets([new(0, 1, 0), new(0, sense * cosine, sense * sine)]);
        var expectedRail = 1 / Math.Tan(Math.Max(degrees, 1) * Math.PI / 360);

        await Assert.That(body.TryGetConstantBlendTraceReach(new(0), 1, out var reach)).IsTrue();
        await Assert.That(reach.RailDistance).IsEqualTo(expectedRail).Within(1e-10);
        await Assert.That(reach.AcrossEdge).IsEqualTo(2 * expectedRail + 1).Within(1e-10);
        await Assert.That(reach.AlongEdge).IsEqualTo(0);
    }

    /// <summary>The first eighth station is the minimum sampled angle of a plane and a bilinear wall.</summary>
    [Test]
    public async Task Should_use_seven_interior_stations_instead_of_the_guide_ends_or_midpoint()
    {
        var flat = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]));
        var wall = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [default, new(0, -1, 0), new(1, 0, 0), new(1, -1, 1)], [0, 0, 1, 1], [0, 0, 1, 1]));
        var body = JoinAlongFirstSide(flat, wall);
        // S(u,v) = (u,-v,uv) gives angle atan(u) to the plane at v = 0.
        var expectedRail = 1 / Math.Tan(Math.Atan(.125) / 2);

        await Assert.That(body.TryGetConstantBlendTraceReach(new(0), 1, out var reach)).IsTrue();
        await Assert.That(reach.RailDistance).IsEqualTo(expectedRail).Within(1e-8);
        await Assert.That(reach.AcrossEdge).IsEqualTo(2 * expectedRail + 1).Within(1e-8);
        await Assert.That(reach.AlongEdge).IsEqualTo(0);
    }

    /// <summary>Refuses a guide without two support faces and clears the result.</summary>
    [Test]
    public async Task Should_refuse_a_one_face_guide()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 2);

        await Assert.That(sheet.TryGetConstantBlendTraceReach(new(0), 1, out var reach)).IsFalse();
        await Assert.That(reach).IsEqualTo(default(ConstantBlendTraceReach));
    }

    /// <summary>Refuses either support axis when its natural knot rectangle exceeds the active drop domain.</summary>
    [Test]
    [Arguments(true, true)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(false, false)]
    public async Task Should_refuse_an_exterior_knot_outside_the_active_support(bool alongU, bool atStart)
    {
        double[] unit = [0, 0, 1, 1];
        double[] exterior = atStart ? [-1, 0, 1, 1] : [0, 0, 1, 2];
        var flat = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], unit, unit));
        var wall = BrepPrimitives.CreateSurfaceSheet(BSplineSurface.CreateUnclamped(1, 1,
            [default, new(0, 0, 1), new(1, 0, 0), new(1, 0, 1)], alongU ? exterior : unit, alongU ? unit : exterior));
        var body = JoinAlongFirstSide(flat, wall);
        var guide = new BrepEdgeId(0);

        await Assert.That(body.GetRadialEdgeUses(guide).Length).IsEqualTo(2);
        await Assert.That(wall.Faces[0].NurbsForm.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(0, 0, 1, 1));
        await Assert.That(body.TryGetConstantBlendTraceReach(guide, 1, out var reach)).IsFalse();
        await Assert.That(reach).IsEqualTo(default(ConstantBlendTraceReach));
    }

    /// <summary>Refuses a clamped axis with multiple spans when the native search can skip its first or last span.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_refuse_a_clamped_short_terminal_span(bool atStart)
    {
        var narrow = Math.ScaleB(1, -44);
        var split = atStart ? narrow : 1 - narrow;
        double[] unit = [0, 0, 1, 1];
        var flat = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], unit, unit));
        var wall = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [default, new(0, 0, split), new(0, 0, 1), new(1, 0, 0), new(1, 0, split), new(1, 0, 1)],
            unit, [0, 0, split, 1, 1]));
        var body = JoinAlongFirstSide(flat, wall);
        var guide = new BrepEdgeId(0);

        await Assert.That(body.GetRadialEdgeUses(guide).Length).IsEqualTo(2);
        await Assert.That(wall.Faces[0].NurbsForm.DomainV).IsEqualTo((0d, 1d));
        await Assert.That(body.TryGetConstantBlendTraceReach(guide, 1, out var reach)).IsFalse();
        await Assert.That(reach).IsEqualTo(default(ConstantBlendTraceReach));
    }

    /// <summary>Refuses a regular spline support above the native surface degree ceiling.</summary>
    [Test]
    public async Task Should_refuse_an_axis_above_degree_seventeen()
    {
        const int degree = 18;
        double[] unit = [0, 0, 1, 1];
        var flat = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], unit, unit));
        var knots = Enumerable.Repeat(0d, degree + 1).Concat(Enumerable.Repeat(1d, degree + 1)).ToArray();
        var controls = new Point3d[2 * (degree + 1)];
        for (var i = 0; i <= degree; i++)
        {
            controls[2 * i] = new(i / (double)degree, 0, 0);
            controls[2 * i + 1] = new(i / (double)degree, 0, 1);
        }
        var wall = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(degree, 1, controls, knots, unit));
        var body = JoinAlongFirstSide(flat, wall);
        var guide = new BrepEdgeId(0);

        await Assert.That(body.GetRadialEdgeUses(guide).Length).IsEqualTo(2);
        await Assert.That(body.TryGetConstantBlendTraceReach(guide, 1, out var reach)).IsFalse();
        await Assert.That(reach).IsEqualTo(default(ConstantBlendTraceReach));
    }

    private static Brep JoinAlongFirstSide(Brep flat, Brep wall)
    {
        var vertices = flat.Vertices.ToArray().Concat(wall.Vertices[2..].ToArray()).ToArray();
        var edges = new List<BrepEdge>(flat.Edges.ToArray());
        var wallTrims = wall.Loops[0].Edges.ToArray();
        BrepVertexId Map(BrepVertexId id) => id.Index < 2 ? id : new(flat.Vertices.Length + id.Index - 2);
        for (var i = 1; i < wallTrims.Length; i++)
        {
            var edge = wall.GetEdge(wallTrims[i].Edge);
            wallTrims[i] = wallTrims[i] with { Edge = new(edges.Count) };
            edges.Add(edge with { StartVertex = Map(edge.StartVertex!.Value), EndVertex = Map(edge.EndVertex!.Value) });
        }
        BrepFaceUse[] sides = [new(new(0), false), new(new(0), true), new(new(1), false), new(new(1), true)];
        return new(vertices, edges.ToArray(), [flat.Loops[0], new(wallTrims)],
            [flat.Faces[0], wall.Faces[0].WithLoops([new(1)])], [new(new(0), sides)], [new(true, [new(0)])]);
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d midpoint) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length < 1e-8;
        });
}
