// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class CurvedBooleanStripTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    [Arguments("plane-strip", 1e-3, 4e-4, 6e-4)]
    [Arguments("cylinder-strip", 2.2e-3, 8e-4, 1.5e-3)]
    [Arguments("cone-strip", 2.5e-3, 8e-4, 1.8e-3)]
    public async Task Should_compare_the_entire_certified_strip_to_the_pinned_support(string name,
        double large, double small, double deviation)
    {
        var u = new[] { 0d, 1d };
        var isPlane = name == "plane-strip";
        var slope = name == "cone-strip" ? .25 : 0d;
        ISurface3d support = name switch
        {
            "plane-strip" => new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
            "cylinder-strip" => new CylinderSurface3d(Frame3d.Identity, 2),
            _ => new ConeSurface3d(Frame3d.Identity, 2, Math.Atan(slope)),
        };
        var controls = (from x in u from y in u select isPlane
            ? new Point3d(x, y, x * .001)
            : new Point3d(2 + x * .002 + y * slope, 0, y)).ToArray();
        var net = new BSplineSurface(1, 1, controls, [0, 0, 1, 1], [0, 0, 1, 1], [1, 1, 1, 1]);
        var expected = (await Native())[name];
        var observed = new[]
        {
            Accept(0, large), Accept(0, small), Accept(deviation, large), Accept(double.NaN, large),
            Accept(0, large, -.1)
        };
        await Assert.That(observed.SequenceEqual(expected.Select(value => value == 1))).IsTrue();
        await Assert.That(observed[0]).IsTrue();

        bool Accept(double error, double tolerance, double lower = 0) =>
            CurvedStripGeometry.IsWithinSupport(net, support, error, tolerance, Boundary(lower), default);
    }

    [Test]
    public async Task Should_refuse_junctions_across_either_seam_and_check_for_gaps_between_uv_boxes()
    {
        var native = await Native();
        var first = new Bounds2d(.4, .1, .45, .2);
        var last = new Bounds2d(.45, .2, .5, .3);
        var expected = native["junction"];
        var near = Join(new(.45, .2), new(.4501, .2));
        await Assert.That(near).IsEqualTo(new Bounds2d(expected[0], expected[1], expected[2], expected[3]));
        await Assert.That(Join(new(.001, .2), new(.999, .2)).HasValue).IsEqualTo(expected[4] == 1);
        await Assert.That(Join(new(.4, 0), new(.4, 1)).HasValue).IsEqualTo(expected[5] == 1);
        await Assert.That(Join(new(double.NaN, .2), new(.4, .2)).HasValue).IsEqualTo(expected[6] == 1);

        var slabs = CurvedStripGeometry.Slabs([new(0, 0, .25, .5), new(.75, .5, 1, 1)]);
        await Assert.That(slabs.Select(slab => slab.HasValue)
            .SequenceEqual(native["slab-gap"].Select(value => value == 1))).IsTrue();

        Bounds2d? Join(Point2d a, Point2d b) => CurvedStripGeometry.Join(first, last, a, b, Unit);
    }

    [Test]
    public async Task Should_keep_crossings_when_another_event_is_on_the_side_piece()
    {
        var native = await Native();
        var v = new BrepVertexId(3);
        var w = new BrepVertexId(4);
        var n = new BrepEdgeId(7);
        var other = new BrepEdgeId(8);
        (BrepVertexId? Start, BrepVertexId? End)[] vertices = [(v, w), (w, v), (v, v), (w, w), (null, null)];
        var ends = vertices.Select(pair => CurvedStripGeometry.EndAt(new(default!, new(0, 1), pair.Start, pair.End), v)
            switch { true => 1d, false => 0d, _ => -1d }).ToArray();
        await Assert.That(ends.SequenceEqual(native["end-at"])).IsTrue();

        BrepClosestPoint[] events =
        [
            new(default, 0, edge: n, edgeParameter: .1), new(default, 0, edge: n, edgeParameter: 0),
            new(default, 0, edge: n, edgeParameter: .25), new(default, 0, edge: n, edgeParameter: double.NaN),
            new(default, 0, edge: n, edgeParameter: .5), new(default, 0, edge: other, edgeParameter: .1),
            new(default, 0, vertex: v), new(default, 0, vertex: w), new(default, 0)
        ];
        var found = events.Select(witness => Check(witness, .25)).Append(Check(events[7], 1)).ToArray();
        await Assert.That(found.SequenceEqual(native["side-event"].Select(value => value == 1))).IsTrue();

        bool Check(BrepClosestPoint witness, double end) =>
            CurvedStripGeometry.IsEventOnEdgePiece(witness, n, v, w, 1, new(0, end));
    }

    [Test]
    public async Task Should_check_the_lift_over_the_entire_boundary_and_charge_the_definition_deviation()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var net = plane.CreatePatch(Unit);
        var piece = Boundary(0)[0];
        var lifted = BSplineCurve.CreateCubicFromControlPoints([default, new(0, 1d / 3, 0), new(0, 2d / 3, 0), new(0, 1, 0)]);
        var bowed = BSplineCurve.CreateCubicFromControlPoints([default, new(0, 1d / 3, .01), new(0, 2d / 3, .01), new(0, 1, 0)]);
        await Assert.That(Check(lifted, 1e-5)).IsTrue();
        await Assert.That(Check(lifted, 2e-4)).IsFalse();
        await Assert.That(Check(bowed, 0)).IsFalse();
        var canceled = new CancellationToken(canceled: true);
        await Assert.That(() => CurvedStripGeometry.IsWithinSupport(net, plane, 0, 1e-4, Boundary(0), canceled))
            .Throws<OperationCanceledException>();

        bool Check(BSplineCurve curve, double deviation) =>
            CurvedStripGeometry.IsLiftWithin(curve, piece, net, deviation, 1e-4, 1e-6, default);
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_drop_only_the_redundant_curve_before_creating_proto_topology(bool swap, bool otherEvent)
    {
        const double offset = .125;
        const double height = .025;
        const double tolerance = .00015;
        // z = height * u * (u - offset * v), so z = 0 meets the sheet along u = 0 and u = offset * v.
        var net = new BSplineSurface(2, 1,
            [default, new(0, 1, 0), new(.5, 0, 0), new(.5, 1, -.5 * height * offset),
                new(1, 0, height), new(1, 1, height * (1 - offset))], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var neighbor = Sheet([new(-1, 0, 0), default, new(0, 1, 0), new(-1, 1, 0)]);
        var first = BrepStitcher.IntoShell([BrepPrimitives.CreateSurfaceSheet(net), neighbor], 1e-9).Body;
        var second = Sheet([new(-1, -.25, 0), new(1, -.25, 0), new(1, 1.25, 0), new(-1, 1.25, 0)]);
        if (otherEvent)
        {
            // This plane cuts the side edge between the coincident neighbor and the end of the crossing.
            const double station = offset / 2;
            var cutter = Sheet([new(station, -.5, -1), new(station, 1.5, -1), new(station, 1.5, 1), new(station, -.5, 1)]);
            second = BrepStitcher.IntoShell([second, cutter], 1e-9).Body;
        }
        var geometric = Intersect(false);
        var filtered = Intersect(true);
        await Assert.That(geometric.CoincidentFaces.Length).IsEqualTo(1);
        await Assert.That(filtered.CoincidentFaces.Length).IsEqualTo(1);
        await Assert.That(geometric.Edges.Length).IsEqualTo(otherEvent ? 6 : 5);
        await Assert.That(filtered.Edges.Length).IsEqualTo(otherEvent ? 6 : 4);
        await Assert.That(EndsAtCrossing(geometric)).IsTrue();
        await Assert.That(EndsAtCrossing(filtered)).IsEqualTo(otherEvent);
        if (!otherEvent)
            await Assert.That(filtered.IsolatedVertices.IsEmpty).IsTrue();

        ProtoBodyFaceIntersections Intersect(bool filter) =>
            ProtoTopologyManager.IntersectBodyFaces(swap ? second : first, swap ? first : second, tolerance,
                applyBooleanStripRules: filter);

        static Brep Sheet(Point3d[] points) => BrepPrimitives.CreatePlanarFaces(
            Enumerable.Range(0, points.Length).Select(i => (ICurve3d)new LineSegment3d(points[i], points[(i + 1) % points.Length])).ToArray());

        static bool EndsAtCrossing(ProtoBodyFaceIntersections result)
        {
            var end = new Point3d(offset, 1, 0);
            foreach (var id in result.Edges)
            {
                var edge = result.Topology.GetEdge(id);
                if (edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(end).Length < 1e-9 ||
                    edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(end).Length < 1e-9)
                    return true;
            }
            return false;
        }
    }

    private static CurvedStripBoundary[] Boundary(double lower) =>
    [
        Segment(new(0, lower), new(0, 1)),
        Segment(new(0, 1), new(.5, 1)),
        Segment(new(.5, 1), new(.5, lower)),
        Segment(new(.5, lower), new(0, lower))
    ];

    private static CurvedStripBoundary Segment(Point2d start, Point2d end) =>
        new(new BSplineCurve2d(1, [start, end], [0, 0, 1, 1]), 0, 1);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("curved_boolean_strips", "TEDTOOLKIT_CURVED_BOOLEAN_STRIPS_REFERENCE");
}
