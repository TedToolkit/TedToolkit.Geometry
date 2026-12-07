using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class LinkRebuildTests
{
    /// <summary>Keeps a constraint on a surviving supporting line and retires dimensions that read the removed extent.</summary>
    [Test]
    public async Task Should_keep_incidence_on_a_chamfered_edge()
    {
        var native = NativeCase.Read("trimmed-edge-keeps-incidence-and-loses-extent");
        SketchPoint2d[] stored = [new(new(-10, -10), true), new(new(10, -10), true), new(new(10, 10), true),
            new(new(-10, 10), true), new(new(3, 10)), new(new(10, -10))];
        var authored = new SketchSolveRequest2d(stored)
        {
            Segments = [new(0, 1), new(1, 2), new(2, 3), new(3, 0)],
            PointCurveConstraints = [new(PointCurveConstraintKind.OnCurve, 4, Segment(2))],
            PointConstraints = [new(PointConstraintKind.Coincident, 5, 1)],
            SegmentConstraints = [new(SegmentConstraintKind.Length, 2) { Value = 20 }],
            ConstraintOrder = [new(SketchConstraintFamily2d.PointCurve, 0), new(SketchConstraintFamily2d.Segment, 0),
                new(SketchConstraintFamily2d.Point, 0)],
        };
        var replacement = new SketchSolveRequest2d([new(new(-8, -10)), new(new(8, -10)), new(new(10, -8)), new(new(10, 8)),
            new(new(8, 10)), new(new(-8, 10)), new(new(-10, 8)), new(new(-10, -8))])
        {
            Segments = [new(0, 1), new(1, 2), new(2, 3), new(3, 4), new(4, 5), new(5, 6), new(6, 7), new(7, 0)],
        };
        var rebuilt = SketchConstraintSolver.RebindProjectedLink(authored, [0, 1, 2, 3],
            [Segment(0), Segment(1), Segment(2), Segment(3)], replacement);
        var top = rebuilt.Curves.Single(match => match.Previous == Segment(2));
        var result = SketchConstraintSolver.Solve(rebuilt.Request);
        var kept = new[] { rebuilt.Request.PointCurveConstraints.Length == 1, !rebuilt.Request.PointConstraints.IsEmpty,
            !rebuilt.Request.SegmentConstraints.IsEmpty };
        var reboundOrder = rebuilt.Request.ConstraintOrder.ToArray();
        var offsetRebound = rebuilt.TryRebindOffsetSource(new(Segment(2)), out _);
        var lostCorner = rebuilt.PointMap[1];
        var removed = rebuilt.RemovedConstraints;
        var attachment = rebuilt.Request.PointCurveConstraints[0];
        var segment = result.Segments[top.Current.Index];
        var faceRebuilt = SketchConstraintSolver.TryRebindProjectedFace(authored, [0, 1, 2, 3],
            [Segment(0), Segment(1), Segment(2), Segment(3)], replacement, out var face);
        var faceMatches = face.RemovedConstraints.AsSpan().SequenceEqual(removed.AsSpan()) &&
            face.Curves.AsSpan().SequenceEqual(rebuilt.Curves.AsSpan());

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(faceRebuilt && faceMatches).IsTrue();
        await Assert.That(removed.Length).IsEqualTo(native.Dropped);
        await Assert.That(kept.SequenceEqual(native.Kept)).IsTrue();
        await Assert.That(lostCorner).IsEqualTo(-1);
        await Assert.That(top.IsPartial && top.RetainsIdentity).IsTrue();
        await Assert.That(attachment.Curve).IsEqualTo(top.Current);
        await Assert.That(offsetRebound).IsFalse();
        await Assert.That(reboundOrder.Single()).IsEqualTo(new SketchConstraintRef2d(SketchConstraintFamily2d.PointCurve, 0));
        await Assert.That(result.Points[segment.Start].Position.DistanceTo(native.PointAt(0))).IsLessThan(1e-8);
        await Assert.That(result.Points[segment.End].Position.DistanceTo(native.PointAt(1))).IsLessThan(1e-8);
    }

    /// <summary>Rebinds a named rational spline to the same whole projected arc, including reversal of the offset source.</summary>
    [Test]
    public async Task Should_rebind_a_named_reversed_spline_as_an_arc()
    {
        var native = NativeCase.Read("named-spline-becomes-the-same-reversed-arc");
        var spline = new SketchCurveRef2d(SketchCurveKind2d.ControlSpline, 0);
        var arc = new SketchCurveRef2d(SketchCurveKind2d.Arc, 0);
        var half = Math.Sqrt(.5);
        var authored = new SketchSolveRequest2d([new(new(0, 1), true), new(new(1, 1), true), new(new(1, 0), true), new(new(half, half))])
        {
            ControlSplines = [new([0, 1, 2], 2, IsFixed: true) { Knots = [0, 0, 0, 1, 1, 1], Weights = [1, half, 1] }],
            PointCurveConstraints = [new(PointCurveConstraintKind.OnCurve, 3, spline)],
        };
        var replacement = new SketchSolveRequest2d([new(new(0, 0)), new(new(1, 0)), new(new(0, 1))])
        {
            Arcs = [new(0, 1, 2)],
        };
        var rebuilt = SketchConstraintSolver.RebindProjectedLink(authored, [0, 1, 2], [spline], replacement, [new(spline, arc)]);
        var result = SketchConstraintSolver.Solve(rebuilt.Request);
        var remapped = rebuilt.TryRebindOffsetSource(new(spline), out var source);
        var incidence = rebuilt.Request.PointCurveConstraints[0];
        var removed = rebuilt.RemovedConstraints.Length;
        var kind = rebuilt.Curves.Single().Current.Kind;

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(removed).IsEqualTo(native.Dropped);
        await Assert.That(incidence.Curve == arc).IsEqualTo(native.Kept.Single());
        await Assert.That(kind).IsEqualTo(SketchCurveKind2d.Arc);
        await Assert.That(remapped).IsTrue();
        await Assert.That(source).IsEqualTo(new SketchOffsetSource2d(arc, false));
    }

    /// <summary>Preserves concentric order and declines to select between equally good candidates.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_pair_only_unambiguous_concentric_circles(bool tie)
    {
        var native = NativeCase.Read(tie ? "ambiguous-concentric-circle-is-unclaimed" : "concentric-circles-follow-radius-rank");
        var authored = new SketchSolveRequest2d([new(new(0, 0), true), new(new(10, 0)), new(new(8, 0))])
        {
            Circles = [new(0, 10, true), new(0, 8, true)],
            PointCurveConstraints = [new(PointCurveConstraintKind.OnCurve, 1, Circle(0)), new(PointCurveConstraintKind.OnCurve, 2, Circle(1))],
        };
        var replacement = new SketchSolveRequest2d([new(new(0, 0)), new(new(42, 0))])
        {
            Circles = tie ? [new(0, 9)] : [new(0, 8), new(0, 6)],
        };
        var rebuilt = SketchConstraintSolver.RebindProjectedLink(authored, [0], [Circle(0), Circle(1)], replacement);
        var result = SketchConstraintSolver.Solve(rebuilt.Request);
        var matches = rebuilt.Curves;
        var kept = new[] { matches.Any(match => match.Previous == Circle(0)), matches.Any(match => match.Previous == Circle(1)) };
        var radii = matches.Select(match => result.Circles[match.Current.Index].Radius).ToArray();
        var removed = rebuilt.RemovedConstraints.Length;

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(removed).IsEqualTo(native.Dropped);
        await Assert.That(kept.SequenceEqual(native.Kept)).IsTrue();
        await Assert.That(radii.SequenceEqual(native.Radii)).IsTrue();
    }

    /// <summary>Keeps the stored split of a circular link and the references of both old spans.</summary>
    [Test]
    public async Task Should_keep_both_halves_when_a_projection_supplies_one_circle()
    {
        var native = NativeCase.Read("saved-halves-survive-a-whole-circle-projection");
        var authored = new SketchSolveRequest2d([new(new(0, 0), true), new(new(5, 0), true), new(new(-5, 0), true)])
        {
            Arcs = [new(0, 1, 2, IsFixed: true), new(0, 2, 1, IsFixed: true)],
        };
        var replacement = new SketchSolveRequest2d([new(new(0, 0))]) { Circles = [new(0, 7)] };
        var rebuilt = SketchConstraintSolver.RebindProjectedLink(authored, [0, 1, 2], [Arc(0), Arc(1)], replacement);
        var result = SketchConstraintSolver.Solve(rebuilt.Request);
        var (first, second) = (result.Arcs[0], result.Arcs[1]);
        var kept = new[] { rebuilt.TryRebindOffsetSource(new(Arc(0)), out _), rebuilt.TryRebindOffsetSource(new(Arc(1)), out _) };
        var removed = rebuilt.RemovedConstraints.Length;
        var grown = new SketchSolveRequest2d([new(new(0, 0))]) { Circles = [new(0, 8)] };
        var next = SketchConstraintSolver.RebindProjectedLink(rebuilt.Request, rebuilt.LinkedPoints.AsSpan(),
            rebuilt.LinkedCurves.AsSpan(), grown);
        var nextResult = SketchConstraintSolver.Solve(next.Request);

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Circles.IsEmpty).IsTrue();
        await Assert.That(kept.SequenceEqual(native.Kept)).IsTrue();
        await Assert.That(removed).IsEqualTo(native.Dropped);
        await Assert.That(first.End).IsEqualTo(second.Start);
        await Assert.That(first.Start).IsEqualTo(second.End);
        await Assert.That(result.GetArcDimensions(0).Radius).IsEqualTo(native.Radii[0]).Within(1e-8);
        await Assert.That(result.GetArcDimensions(1).Radius).IsEqualTo(native.Radii[1]).Within(1e-8);
        await Assert.That(nextResult.Succeeded).IsTrue();
        await Assert.That(nextResult.GetArcDimensions(1).Radius).IsEqualTo(8).Within(1e-8);
    }

    /// <summary>Recovers the original arc when a projection represents it with a reversed rational spline.</summary>
    [Test]
    public async Task Should_recover_a_saved_arc_from_a_rational_spline_projection()
    {
        var native = NativeCase.Read("projected-spline-recovers-the-saved-arc");
        var authored = new SketchSolveRequest2d([new(new(0, 0), true), new(new(1, 0), true), new(new(0, 1), true)])
        {
            Arcs = [new(0, 1, 2, IsFixed: true)],
            ArcConstraints = [new(ArcConstraintKind.Radius, 0, 1)],
        };
        var replacement = new SketchSolveRequest2d([new(new(0, 1)), new(new(1, 1)), new(new(1, 0))])
        {
            ControlSplines = [new([0, 1, 2], 2) { Knots = [0, 0, 0, 1, 1, 1], Weights = [1, Math.Sqrt(.5), 1] }],
        };
        var rebuilt = SketchConstraintSolver.RebindProjectedLink(authored, [0, 1, 2], [Arc(0)], replacement);
        var result = SketchConstraintSolver.Solve(rebuilt.Request);
        var arc = result.Arcs.Single();
        var rebound = rebuilt.TryRebindOffsetSource(new(Arc(0)), out var source);
        var removed = rebuilt.RemovedConstraints.Length;

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(removed).IsEqualTo(native.Dropped);
        await Assert.That(result.Points.Length).IsEqualTo(3);
        await Assert.That(rebound).IsEqualTo(native.Kept.Single());
        await Assert.That(source).IsEqualTo(new SketchOffsetSource2d(Arc(0), true));
        await Assert.That(result.GetArcDimensions(0).Radius).IsEqualTo(native.Radii.Single()).Within(1e-8);
        await Assert.That(result.Points[arc.Start].Position.DistanceTo(native.PointAt(0))).IsLessThan(1e-8);
        await Assert.That(result.Points[arc.End].Position.DistanceTo(native.PointAt(1))).IsLessThan(1e-8);
    }

    /// <summary>Moves a radius and a coincident endpoint onto the surviving circle and retires an arc sweep.</summary>
    [Test]
    public async Task Should_convert_arc_support_constraints_when_only_the_circle_remains()
    {
        var native = NativeCase.Read("arc-to-circle-keeps-round-and-endpoint-attachments");
        var authored = new SketchSolveRequest2d([new(new(0, 0), true), new(new(5, 0), true), new(new(0, 5), true), new(new(0, 5)), new(new(8, 1))])
        {
            Arcs = [new(0, 1, 2, IsFixed: true)], Segments = [new(1, 4)],
            ArcConstraints = [new(ArcConstraintKind.Sweep, 0, Math.PI / 2), new(ArcConstraintKind.Radius, 0, 5)],
            PointConstraints = [new(PointConstraintKind.Coincident, 3, 2)],
            ConstraintOrder = [new(SketchConstraintFamily2d.Arc, 0), new(SketchConstraintFamily2d.Arc, 1),
                new(SketchConstraintFamily2d.Point, 0)],
        };
        var rebuilt = SketchConstraintSolver.RebindProjectedLink(authored, [0, 1, 2], [Arc(0)],
            new SketchSolveRequest2d([new(new(0, 0))]) { Circles = [new(0, 5)] });
        var geometry = rebuilt.Request;
        var result = SketchConstraintSolver.Solve(geometry);
        var kept = new[] { !geometry.ArcConstraints.IsEmpty, !geometry.CircleConstraints.IsEmpty, !geometry.PointCurveConstraints.IsEmpty };
        var curve = rebuilt.Curves.Single(match => match.Previous == Arc(0));
        var order = geometry.ConstraintOrder.ToArray();
        var detached = result.Segments[0].Start;
        var constraints = geometry.PointCurveConstraints.ToArray();
        var removed = rebuilt.RemovedConstraints;

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(removed.Length).IsEqualTo(native.Dropped);
        await Assert.That(kept.SequenceEqual(native.Kept)).IsTrue();
        await Assert.That(curve.Current).IsEqualTo(Circle(0));
        await Assert.That(curve.IsPartial).IsTrue();
        await Assert.That(order.Select(address => address.Family).SequenceEqual(
            [SketchConstraintFamily2d.Circle, SketchConstraintFamily2d.PointCurve, SketchConstraintFamily2d.PointCurve])).IsTrue();
        await Assert.That(constraints.Length).IsEqualTo(2);
        await Assert.That(constraints.Any(constraint => constraint.Point == detached && constraint.Curve == Circle(0))).IsTrue();
        await Assert.That(result.Points[detached].Position.DistanceTo(native.PointAt(0))).IsLessThan(1e-8);
    }

    /// <summary>Prefers the line with a dependent offset when a legacy reversed pair resolves to one projected edge.</summary>
    [Test]
    public async Task Should_keep_the_offset_source_when_duplicate_lines_coalesce()
    {
        var native = NativeCase.Read("duplicate-line-keeps-the-offset-source");
        var authored = new SketchSolveRequest2d([new(new(5, 5), true), new(new(15, 5), true), new(new(5, 3)), new(new(15, 3))])
        {
            Segments = [new(0, 1), new(1, 0), new(2, 3)],
        };
        var fresh = new SketchSolveRequest2d([new(new(5, 5)), new(new(17, 5))]) { Segments = [new(0, 1)] };
        var rebuilt = SketchConstraintSolver.RebindProjectedLink(authored, [0, 1], [Segment(0), Segment(1)], fresh,
            dependentSources: [Segment(0)]);
        var kept = new[] { rebuilt.TryRebindOffsetSource(new(Segment(0)), out var source),
            rebuilt.TryRebindOffsetSource(new(Segment(1)), out _) };
        var output = rebuilt.Curves.Single(match => match.Previous == Segment(2)).Current;
        var result = SketchConstraintSolver.SolveWithOffsets(rebuilt.Request, [new(source.Curve, output, -2, source.Forward)]);
        var segment = result.Segments[output.Index];
        var removed = rebuilt.RemovedConstraints.Length;

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(kept.SequenceEqual(native.Kept)).IsTrue();
        await Assert.That(removed).IsEqualTo(native.Dropped);
        await Assert.That(result.Points[segment.Start].Position.DistanceTo(native.PointAt(0))).IsLessThan(1e-8);
        await Assert.That(result.Points[segment.End].Position.DistanceTo(native.PointAt(1))).IsLessThan(1e-8);
    }

    /// <summary>Retains an authored segment with its original endpoint when the source vertex has no replacement.</summary>
    [Test]
    public async Task Should_detach_an_unmatched_vertex_used_by_authored_geometry()
    {
        var authored = new SketchSolveRequest2d([new(new(0, 0), true), new(new(8, 0), true), new(new(0, 4))])
        {
            Segments = [new(0, 1), new(2, 0)],
        };
        var rebuilt = SketchConstraintSolver.RebindProjectedLink(authored, [0, 1], [Segment(0)], new SketchSolveRequest2d([]));
        var result = SketchConstraintSolver.Solve(rebuilt.Request);
        var detached = result.Points[rebuilt.PointMap[0]];
        var retainedCurve = rebuilt.Curves.Single();
        var end = result.Segments.Single().End;
        var pointIndex = rebuilt.PointMap[0];

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(retainedCurve.Previous).IsEqualTo(Segment(1));
        await Assert.That(end).IsEqualTo(pointIndex);
        await Assert.That(detached.IsFixed).IsFalse();
        await Assert.That(detached.Position).IsEqualTo(new Point2d(0, 0));
    }

    /// <summary>Treats a smaller segment within the old support as a surviving piece even when it is the only projected edge.</summary>
    [Test]
    public async Task Should_not_move_a_cut_end_to_the_end_of_a_shortened_piece()
    {
        var authored = new SketchSolveRequest2d([new(new(0, 0), true), new(new(8, 0), true), new(new(0, 0)), new(new(4, 0))])
        {
            Segments = [new(0, 1)],
            PointConstraints = [new(PointConstraintKind.Coincident, 2, 0)],
            PointCurveConstraints = [new(PointCurveConstraintKind.OnCurve, 3, Segment(0))],
        };
        var replacement = new SketchSolveRequest2d([new(new(2, 0)), new(new(6, 0))]) { Segments = [new(0, 1)] };
        var rebuilt = SketchConstraintSolver.RebindProjectedLink(authored, [0, 1], [Segment(0)], replacement);
        var result = SketchConstraintSolver.Solve(rebuilt.Request);
        var piece = rebuilt.Curves.Single();
        var removed = rebuilt.RemovedConstraints;
        var index = rebuilt.PointMap[0];

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(removed.Single()).IsEqualTo(new SketchConstraintRef2d(SketchConstraintFamily2d.Point, 0));
        await Assert.That(piece.IsPartial).IsTrue();
        await Assert.That(index).IsEqualTo(-1);
    }

    private static SketchCurveRef2d Segment(int index) => new(SketchCurveKind2d.Segment, index);
    private static SketchCurveRef2d Circle(int index) => new(SketchCurveKind2d.Circle, index);
    private static SketchCurveRef2d Arc(int index) => new(SketchCurveKind2d.Arc, index);

    [Test]
    public async Task Should_match_nested_rectangles_by_boundary_before_remapping_a_constraint()
    {
        var native = NativeCase.Read("nested-rectangles-keep-boundary-and-constraint-identity");
        var stored = AnalyticFace([(-38, -28, 38, 28), (-40, -30, 40, 30)], []);
        var authored = new SketchSolveRequest2d([.. stored.Points, new(new(-38, -28))])
        {
            Segments = stored.Segments,
            PointConstraints = [new(PointConstraintKind.Coincident, 8, 0)],
        };
        var replacement = AnalyticFace([(-41, -36, 41, 36), (-38, -33, 38, 33)], []);
        var curveAddresses = Enumerable.Range(0, 8).Select(Segment).ToArray();
        if (!SketchConstraintSolver.TryRebindProjectedFace(authored, Enumerable.Range(0, 8).ToArray(), curveAddresses,
            replacement, out var updated))
            throw new InvalidOperationException("The unambiguous nested face was refused.");
        var solved = SketchConstraintSolver.Solve(updated.Request);
        var innerCorner = solved.Points[updated.PointMap[0]].Position;
        var outerCorner = solved.Points[updated.PointMap[4]].Position;
        var witness = solved.Points[updated.PointMap[8]].Position;
        var kept = updated.Curves.All(match => match.RetainsIdentity && !match.IsPartial) &&
            updated.Curves.Length == 8 && updated.Request.PointConstraints.Length == 1;

        await Assert.That(solved.Succeeded).IsTrue();
        await Assert.That(kept).IsEqualTo(native.Kept.Single());
        await Assert.That(innerCorner).IsEqualTo(native.PointAt(0));
        await Assert.That(outerCorner).IsEqualTo(native.PointAt(1));
        await Assert.That(witness).IsEqualTo(native.PointAt(2));
    }

    [Test]
    public async Task Should_keep_the_arc_roles_of_a_stationary_hole()
    {
        var native = NativeCase.Read("stationary-hole-keeps-the-shared-arc-center");
        var authored = ArcHole(40);
        var replacement = ArcHole(50);
        if (!SketchConstraintSolver.TryRebindProjectedFace(authored, [0, 1, 2, 3, 4, 5, 6],
            [Segment(0), Segment(1), Segment(2), Segment(3), Arc(0), Arc(1)], replacement, out var updated))
            throw new InvalidOperationException("The stationary hole was refused.");
        var solved = SketchConstraintSolver.Solve(updated.Request);
        var first = updated.Curves.Single(match => match.Previous == Arc(0));
        var second = updated.Curves.Single(match => match.Previous == Arc(1));
        var a = solved.Arcs[first.Current.Index];
        var b = solved.Arcs[second.Current.Index];

        await Assert.That(solved.Succeeded).IsTrue();
        await Assert.That(first.RetainsIdentity && second.RetainsIdentity).IsEqualTo(native.Kept.Single());
        await Assert.That(a.Center).IsEqualTo(b.Center);
        await Assert.That(solved.Points[a.Center].Position).IsEqualTo(native.PointAt(0));
        await Assert.That(solved.Points[a.Start].Position).IsEqualTo(native.PointAt(1));
        await Assert.That(solved.Points[a.End].Position).IsEqualTo(native.PointAt(2));

        static SketchSolveRequest2d ArcHole(double width) =>
            new(new SketchPoint2d[] { new(new(0, 0)), new(new(width, 0)), new(new(width, 30)), new(new(0, 30)),
                new(new(20, 15)), new(new(25, 15)), new(new(15, 15)) })
            {
                Segments = new SketchSegment2d[] { new(0, 1), new(1, 2), new(2, 3), new(3, 0) },
                Arcs = new SketchArc2d[] { new(4, 5, 6), new(4, 6, 5) },
            };
    }

    [Test]
    public async Task Should_retain_the_curves_of_nested_rounded_boundaries_after_a_reordered_resize()
    {
        var native = NativeCase.Read("nested-rounded-boundaries-keep-their-arc-roles");
        var authored = RoundedFace((38, 28, 2), (40, 30, 4));
        var replacement = RoundedFace((41, 36, 4), (38, 33, 1));
        var points = Enumerable.Range(0, authored.Points.Length).ToArray();
        SketchCurveRef2d[] curves = [.. Enumerable.Range(0, 8).Select(Segment), .. Enumerable.Range(0, 8).Select(Arc)];
        if (!SketchConstraintSolver.TryRebindProjectedFace(authored, points, curves, replacement, out var updated))
            throw new InvalidOperationException("The nested rounded boundaries were refused.");
        var solved = SketchConstraintSolver.Solve(updated.Request);
        var inner = solved.Arcs[updated.Curves.Single(match => match.Previous == Arc(0)).Current.Index];
        var outer = solved.Arcs[updated.Curves.Single(match => match.Previous == Arc(4)).Current.Index];
        var kept = updated.Curves.Length == 16 && updated.Curves.All(match => match.RetainsIdentity);
        int[] sample = [inner.Center, inner.Start, inner.End, outer.Center, outer.Start, outer.End];

        await Assert.That(solved.Succeeded).IsTrue();
        await Assert.That(kept).IsEqualTo(native.Kept.Single());
        for (var index = 0; index < sample.Length; index++)
            await Assert.That(solved.Points[sample[index]].Position.DistanceTo(native.PointAt(index))).IsLessThan(1e-10);

        static SketchSolveRequest2d RoundedFace(params (double X, double Y, double Radius)[] boundaries)
        {
            var points = new List<SketchPoint2d>();
            var lines = new List<SketchSegment2d>();
            var arcs = new List<SketchArc2d>();
            foreach (var (x, y, radius) in boundaries)
            {
                Point2d[] centers = [new(x - radius, -y + radius), new(x - radius, y - radius),
                    new(-x + radius, y - radius), new(-x + radius, -y + radius)];
                Vector2d[] directions = [new(0, -1), new(1, 0), new(0, 1), new(-1, 0)];
                var first = points.Count;
                for (var index = 0; index < centers.Length; index++)
                {
                    var center = centers[index];
                    var group = points.Count;
                    points.Add(new(center));
                    points.Add(new(new Line2d(center, directions[index]).Evaluate(radius)));
                    points.Add(new(new Line2d(center, directions[(index + 1) % 4]).Evaluate(radius)));
                    arcs.Add(new(group, group + 1, group + 2));
                    lines.Add(new(first + 3 * ((index + 3) % 4) + 2, group + 1));
                }
            }
            return new(points.ToArray()) { Segments = lines.ToArray(), Arcs = arcs.ToArray() };
        }
    }

    [Test]
    [Arguments("siblings")]
    [Arguments("touching")]
    [Arguments("crossed")]
    [Arguments("large-circle-crossing")]
    [Arguments("large-line-crossing")]
    [Arguments("nearby-bowtie-crossing")]
    public async Task Should_refuse_an_ambiguous_closed_projection(string scenario)
    {
        var native = NativeCase.Read(scenario);
        var authored = InvalidFace(scenario, changed: false);
        var replacement = InvalidFace(scenario, changed: true);
        var owned = Enumerable.Range(0, authored.Points.Length).ToArray();
        SketchCurveRef2d[] curves = [.. Enumerable.Range(0, authored.Segments.Length).Select(Segment),
            .. Enumerable.Range(0, authored.Circles.Length).Select(Circle)];
        var previous = authored.Points.ToArray();
        var accepted = SketchConstraintSolver.TryRebindProjectedFace(authored, owned, curves, replacement, out var updated);
        var discarded = updated.Request.Points.IsEmpty && updated.Curves.IsDefaultOrEmpty;
        var preserved = authored.Points.SequenceEqual(previous);

        await Assert.That(accepted).IsEqualTo(native.Kept.Single());
        await Assert.That(discarded && preserved).IsTrue();
    }

    [Test]
    public async Task Should_allow_a_shared_corner_and_reject_an_overlapping_boundary()
    {
        var native = NativeCase.Read("shared-corner-is-valid-but-overlap-is-refused");
        var authored = AnalyticFace([(0, 0, 50, 40), (15, 10, 30, 25), (30, 25, 36, 31)], []);
        var noise = ShiftFace(authored, 3e-9);
        var moved = ShiftFace(authored, 5e-7);
        var crossed = AnalyticFace([(0, 0, 50, 40), (15, 10, 30, 25), (29, 25, 35, 31)], []);
        var points = Enumerable.Range(0, authored.Points.Length).ToArray();
        var curves = Enumerable.Range(0, authored.Segments.Length).Select(Segment).ToArray();
        var kept = SketchConstraintSolver.TryRebindProjectedFace(authored, points, curves, noise, out var updated);
        var movedAccepted = SketchConstraintSolver.TryRebindProjectedFace(authored, points, curves, moved, out var movedUpdate);
        var crossedAccepted = SketchConstraintSolver.TryRebindProjectedFace(authored, points, curves, crossed, out _);
        var mappedPoints = updated.LinkedPoints.Length;
        var corner = Array.FindIndex(authored.Points.ToArray(), point => point.Position == new Point2d(30, 25));
        var afterNoise = updated.Request.Points[updated.PointMap[corner]].Position;
        var afterMove = movedUpdate.Request.Points[movedUpdate.PointMap[corner]].Position;

        await Assert.That(kept).IsEqualTo(native.Kept[0]);
        await Assert.That(movedAccepted).IsEqualTo(native.Kept[1]);
        await Assert.That(crossedAccepted).IsEqualTo(native.Kept[2]);
        await Assert.That(mappedPoints).IsEqualTo(11);
        await Assert.That(afterNoise).IsEqualTo(native.PointAt(0));
        await Assert.That(afterMove.DistanceTo(native.PointAt(1))).IsLessThan(1e-12);

        static SketchSolveRequest2d ShiftFace(SketchSolveRequest2d original, double step)
        {
            var points = original.Points.ToArray();
            for (var index = 0; index < points.Length; index++)
            {
                var current = points[index].Position;
                points[index] = points[index] with { Position = new(current.X + step, current.Y) };
            }
            return new(points) { Segments = original.Segments };
        }
    }

    private static SketchSolveRequest2d InvalidFace(string scenario, bool changed) => scenario switch
    {
        "siblings" => AnalyticFace([], changed ? [(0, 0, 10), (0, -2, 1), (0, 2, 1)] : [(0, 0, 10), (-2, 0, 1), (2, 0, 1)]),
        "large-circle-crossing" => LargeCircleFace((1e8 + (changed ? 1 : 10)) / Math.Sqrt(2)),
        "large-line-crossing" => AnalyticFace([(-1e8, 1, 1e8, 10)], [(1e6, changed ? 0 : 5, 2)]),
        "nearby-bowtie-crossing" => changed ? BowtieFace() : AnalyticFace([(-10, -10, 10, 10)], []),
        _ => AnalyticFace([], [(0, 0, 10), (changed ? scenario == "touching" ? 9 : 11 : 0, 0, 1)]),
    };

    private static SketchSolveRequest2d LargeCircleFace(double center) => AnalyticFace([], [(0, 0, 1e8), (center, center, 2)]);

    private static SketchSolveRequest2d BowtieFace()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(.04, .04)), new(new(0, .04)), new(new(.04, 0)),
            new(new(9e8, 0)), new(new(9e8, 10)), new(new(0, 10))];
        return new(points)
        {
            Segments = Enumerable.Range(0, points.Length).Select(index => new SketchSegment2d(index, (index + 1) % points.Length)).ToArray(),
        };
    }

    private static SketchSolveRequest2d AnalyticFace(scoped ReadOnlySpan<(double Left, double Bottom, double Right, double Top)> rectangles,
        scoped ReadOnlySpan<(double X, double Y, double Radius)> circles)
    {
        var points = new List<SketchPoint2d>();
        var segments = new List<SketchSegment2d>();
        var rounds = new List<SketchCircle2d>();
        var addresses = new Dictionary<Point2d, int>();
        foreach (var (left, bottom, right, top) in rectangles)
        {
            var a = AddPoint(left, bottom);
            var b = AddPoint(right, bottom);
            var c = AddPoint(right, top);
            var d = AddPoint(left, top);
            segments.AddRange([new(a, b), new(b, c), new(c, d), new(d, a)]);
        }
        foreach (var (x, y, radius) in circles)
            rounds.Add(new(AddPoint(x, y), radius, IsFixed: true));
        return new(points.ToArray()) { Segments = segments.ToArray(), Circles = rounds.ToArray() };

        int AddPoint(double x, double y)
        {
            var point = new Point2d(x, y);
            if (addresses.TryGetValue(point, out var existing))
                return existing;
            var index = points.Count;
            points.Add(new(point, IsFixed: true));
            addresses.Add(point, index);
            return index;
        }
    }

    private sealed record NativeCase(string Name, int Dropped, bool[] Kept, double[][] Points, double[] Radii)
    {
        internal static NativeCase Read(string name)
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Reference", "link_rebuild.solidcraft.json");
            using var stream = File.OpenRead(path);
            var reference = JsonSerializer.Deserialize<NativeReference>(stream, JsonSerializerOptions.Web);
            if (reference?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
                throw new InvalidDataException("The link rebuild reference must match the SolidCraft pin.");
            return reference.Cases.Single(test => test.Name == name);
        }

        public Point2d PointAt(int index) => new(Points[index][0], Points[index][1]);
    }

    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
