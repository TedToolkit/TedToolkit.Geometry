// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the narrow reversal witness in solidcore-ops/src/stop.rs::the_side_of_a_cut_edge_is_proved_along_all_of_it.

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class EdgeUseSideAlongTests
{
    private static readonly Vector3d PositiveY = new(0, 1, 0);

    /// <summary>Certifies the whole cubic or finds the inward turn that remains between equally spaced samples.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_prove_the_side_of_the_complete_polynomial_edge(bool turnsBack)
    {
        Point3d start = new(0, 10, 0), end = new(2.5855, 13, 0);
        var curve = new BSplineCurve(3,
            [start, new(turnsBack ? 3.1535 : 1, 11, 0), new(turnsBack ? .682 : 2, 12, 0), end],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        Point3d lowerRight = new(6, 10, 0), upperRight = new(6, 13, 0);
        var body = BrepPrimitives.CreatePlanarFaces(
            [curve, new LineSegment3d(start, lowerRight), new LineSegment3d(lowerRight, upperRight),
                new LineSegment3d(upperRight, end)]);
        var edge = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => body.GetEdge(id).Curve is BSplineCurve { Degree: 3 });
        var use = body.GetRadialEdgeUses(edge).ToArray().Single();
        BrepFaceUse faceUse = new(use.Face, false);
        var range = body.GetEdge(edge).Interval;
        for (var i = 0; i <= 8; i++)
        {
            var at = range.Evaluate(i / 8d);
            if (!body.TryGetEdgeUseBinormal(use, at, faceUse, out var sample))
                throw new InvalidOperationException("The authored sample must have an inward binormal.");
            await Assert.That(sample.Binormal.Dot(PositiveY)).IsLessThan(1e-6);
        }

        var decision = body.GetEdgeUseSideAlong(use, faceUse, PositiveY, 1e-6);
        await Assert.That(decision.Status).IsEqualTo(turnsBack
            ? BrepEdgeUseSideAlongStatus.RunsOn : BrepEdgeUseSideAlongStatus.Within);
        if (turnsBack)
        {
            var at = decision.Parameter ?? throw new InvalidOperationException("The decision must include a witness.");
            if (!body.TryGetEdgeUseBinormal(use, at, faceUse, out var witness))
                throw new InvalidOperationException("The witness must have an inward binormal.");
            await Assert.That(witness.Binormal.Dot(PositiveY)).IsGreaterThan(1e-6);
            var fraction = (at - range.Min) / range.Length;
            var startPoint = body.GetEdge(edge).Curve.Evaluate(range.Min);
            var authored = startPoint.OffsetFrom(start).Length < 1e-8 ? fraction : 1 - fraction;
            await Assert.That(authored).IsGreaterThan(.53);
            await Assert.That(authored).IsLessThan(.595);
        }
        else
            await Assert.That(decision.Parameter).IsNull();

        var oppositeUse = body.GetEdgeUseSideAlong(use, new(use.Face, true), PositiveY.Scale(7), 1e-6);
        await Assert.That(oppositeUse.Status).IsEqualTo(decision.Status);
    }

    /// <summary>Encloses the rational derivative of a full circle and leaves the face-normal direction within.</summary>
    [Test]
    public async Task Should_distinguish_in_plane_and_axial_directions_on_a_rational_rim()
    {
        var body = BrepPrimitives.CreatePlanarFaces([new Circle3d(Frame3d.Identity, 2)]);
        var use = body.GetRadialEdgeUses(new(0)).ToArray().Single();
        BrepFaceUse faceUse = new(use.Face, false);
        var axial = body.GetEdgeUseSideAlong(use, faceUse, new(0, 0, 5), 1e-6);
        await Assert.That(axial).IsEqualTo(new BrepEdgeUseSideAlongResult(BrepEdgeUseSideAlongStatus.Within));
        var across = body.GetEdgeUseSideAlong(use, faceUse, new(1, 0, 0), .6);
        await Assert.That(across.Status).IsEqualTo(BrepEdgeUseSideAlongStatus.RunsOn);
        var at = across.Parameter ?? throw new InvalidOperationException("The result must include a witness.");
        if (!body.TryGetEdgeUseBinormal(use, at, faceUse, out var witness))
            throw new InvalidOperationException("The witness must have an inward binormal.");
        await Assert.That(witness.Binormal.X).IsGreaterThan(.6);
    }

    /// <summary>Reports a nonplanar occurrence as unresolved and validates the other query arguments.</summary>
    [Test]
    public async Task Should_leave_a_curved_face_unresolved_and_validate_arguments()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3);
        var wall = new BrepFaceId(0);
        var use = body.GetRadialEdgeUses(new(0)).ToArray().First(edgeUse => edgeUse.Face == wall);
        BrepFaceUse faceUse = new(wall, false);
        var decision = body.GetEdgeUseSideAlong(use, faceUse, PositiveY, .1);
        await Assert.That(decision.Status).IsEqualTo(BrepEdgeUseSideAlongStatus.Undecided);
        await Assert.That(() => body.GetEdgeUseSideAlong(use, faceUse, default, .1)).Throws<ArgumentException>();
        await Assert.That(() => body.GetEdgeUseSideAlong(use, faceUse, PositiveY, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.GetEdgeUseSideAlong(use, faceUse, PositiveY, .1, new CancellationToken(canceled: true)))
            .Throws<OperationCanceledException>();
    }

    /// <summary>Separates an exactly affine spline from a warped net with equal rounded corner differences.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_require_an_exact_affine_tensor_net(bool warped)
    {
        var far = Math.ScaleB(1, 54);
        Point3d[] corners = [new(0, 0, warped ? 1 : 0), new(far, 0, far), new(far, .25, far), new(0, .25, 0)];
        Point3d[] uv = [new(0, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        var edges = new BrepEdge[4];
        var trims = new BrepEdgeUse[4];
        for (var i = 0; i < edges.Length; i++)
        {
            var next = (i + 1) % edges.Length;
            edges[i] = new(new LineSegment3d(corners[i], corners[next]), new(0, 1), new BrepVertexId(i), new BrepVertexId(next));
            trims[i] = new(new(i), false, new LineSegment3d(uv[i], uv[next]));
        }
        var patch = new BSplineSurface(1, 1, [corners[0], corners[3], corners[1], corners[2]], [0, 0, 1, 1], [0, 0, 1, 1]);
        var body = Sheet(corners, edges, trims, new(patch, [new(0)]));

        var result = body.GetEdgeUseSideAlong(new(new(0), 0, 2, false), new(new(0), false), new(1, -.5, 0), 1e-6);
        await Assert.That(result.Status).IsEqualTo(warped ? BrepEdgeUseSideAlongStatus.Undecided : BrepEdgeUseSideAlongStatus.RunsOn);
    }

    /// <summary>Returns a station on the proved side of the knot when a span midpoint rounds to its end.</summary>
    [Test]
    public async Task Should_keep_a_proved_witness_on_its_own_side_of_a_knot()
    {
        var start = Math.BitIncrement(1);
        var turn = Math.BitIncrement(start);
        var end = Math.BitIncrement(turn);
        Point3d[] vertices = [new(1, 0, 0), new(1, 2, 0), new(2, 0, 0), new(2, 2, 0)];
        var profile = new BSplineCurve(1, [vertices[0], new(0, 1, 0), vertices[1]], [start, start, turn, end, end]);
        var edges = new BrepEdge[4];
        edges[0] = new(profile, new(start, end), new BrepVertexId(0), new BrepVertexId(1));
        edges[1] = Segment(0, 2);
        edges[2] = Segment(2, 3);
        edges[3] = Segment(3, 1);
        BrepEdgeUse[] trims = [new(new(0), true, profile), .. Enumerable.Range(1, 3).Select(i => new BrepEdgeUse(new(i), false, edges[i].Curve))];
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var body = Sheet(vertices, edges, trims, new(plane, new(0, 0, 2, 2), [new(0)]));
        BrepEdgeUseReference use = new(new(0), 0, 0, true);
        BrepFaceUse face = new(new(0), false);
        var result = body.GetEdgeUseSideAlong(use, face, PositiveY, .1);
        await Assert.That(result.Status).IsEqualTo(BrepEdgeUseSideAlongStatus.RunsOn);
        await Assert.That(result.Parameter).IsEqualTo((double?)start);

        BrepEdge Segment(int a, int b) => new(new LineSegment3d(vertices[a], vertices[b]), new(0, 1), new BrepVertexId(a), new BrepVertexId(b));
    }

    private static Brep Sheet(Point3d[] points, BrepEdge[] edges, BrepEdgeUse[] trims, BrepFace face) =>
        new(Array.ConvertAll(points, point => new BrepVertex(point)), edges, [new(trims)], [face],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])]);
}
