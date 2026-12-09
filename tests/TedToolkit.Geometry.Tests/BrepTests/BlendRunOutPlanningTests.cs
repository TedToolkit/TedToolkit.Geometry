// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class BlendRunOutPlanningTests
{
    private static double BarEnd => Math.Sqrt(375);

    /// <summary>Checks separate per-edge sizes and the full section on a bar ending on a cylinder.</summary>
    [Test]
    [Arguments(BrepBlendRunOutKind.Chamfer)]
    [Arguments(BrepBlendRunOutKind.Round)]
    public async Task Should_plan_sections_in_selection_order_on_the_curved_end_bar(BrepBlendRunOutKind kind)
    {
        var bar = CreateCurvedEndBar();
        BrepEdgeId[] selected = [Pick(bar, new(BarEnd / 2, 5, 10)), Pick(bar, new(BarEnd / 2, -5, 10))];
        double[] sizes = [.75, 1.25];

        await Assert.That(bar.IsManifoldSolid).IsTrue();
        await Assert.That(bar.TryPlanBlendRunOut(selected, kind, sizes, out var plans)).IsTrue();
        await Assert.That(plans.Length).IsEqualTo(2);
        for (var i = 0; i < plans.Length; i++)
        {
            var plan = plans[i];
            var amount = sizes[i];
            await Assert.That(plan.Edge).IsEqualTo(selected[i]);
            await Assert.That(bar.TryGetStraightWedge(selected[i], out var wedge)).IsTrue();
            await Assert.That(plan.IsConcave).IsFalse();
            await Assert.That(plan.Frame.Origin).IsEqualTo(wedge.Start);
            await Assert.That(plan.Frame.ZAxis.Dot(wedge.Along)).IsEqualTo(1).Within(1e-12);
            await Assert.That(plan.Reach).IsEqualTo(amount).Within(1e-12);

            var padding = 2 * bar.Tolerance;
            var size = new Vector3d(20 + padding, 10 + padding, 10 + padding).Length;
            var past = size + BarEnd + amount;
            await Assert.That(plan.Tolerance).IsEqualTo(size * 1e-9).Within(1e-15);
            await Assert.That(plan.From).IsEqualTo(-past).Within(1e-12);
            await Assert.That(plan.To).IsEqualTo(BarEnd + past).Within(1e-12);

            var halfFace = kind == BrepBlendRunOutKind.Chamfer ? amount / 2 : amount * (1 - 1 / Math.Sqrt(2));
            await CheckPoint(plan.Frame.ToLocal(plan.FacePoint), new(halfFace, halfFace, BarEnd / 2));
            await CheckPoint(plan.Frame.ToLocal(plan.Inside), new(halfFace / 2, halfFace / 2, BarEnd / 2));
            await CheckPoint(plan.Frame.ToLocal(plan.FirstBack), new(amount / 100, 0, BarEnd / 2));
            await CheckPoint(plan.Frame.ToLocal(plan.SecondBack), new(0, amount / 100, BarEnd / 2));

            if (kind == BrepBlendRunOutKind.Chamfer)
            {
                var triangle = (BrepBlendRunOutSection.Triangle)plan.Section;
                await CheckChartPoint(triangle.FirstContact, new(amount, 0));
                await CheckChartPoint(triangle.SecondContact, new(0, amount));
            }
            else
            {
                var round = (BrepBlendRunOutSection.Round)plan.Section;
                await CheckChartPoint(round.FirstContact, new(amount, 0));
                await CheckChartPoint(round.SecondContact, new(0, amount));
                await CheckChartPoint(round.Center, new(amount, amount));
                await Assert.That(round.Radius).IsEqualTo(amount);
                await Assert.That(round.StartRadians).IsEqualTo(-Math.PI / 2).Within(1e-12);
                await Assert.That(round.SweepRadians).IsEqualTo(-Math.PI / 2).Within(1e-12);
                await CheckChartPoint(round.BehindSecond, new(-amount / 10, amount));
                await CheckChartPoint(round.BehindCorner, new(-amount / 10, -amount / 10));
                await CheckChartPoint(round.BehindFirst, new(amount, -amount / 10));
            }
        }
    }

    /// <summary>Checks that both round contacts use the same tangent circle on square, acute and obtuse guides.</summary>
    [Test]
    [Arguments(0.0)]
    [Arguments(.125)]
    [Arguments(-.125)]
    public async Task Should_share_one_tangent_circle_and_closed_backing_at_the_round_contacts(double tilt)
    {
        const double radius = 2;
        const double roundoff = 8e-15;
        const double geometryTolerance = 1e-12;
        var bar = CreateCurvedEndBar(tilt);
        var guide = Pick(bar, new(BarEnd / 2, -5, 0));
        await Assert.That(bar.TryPlanBlendRunOut([guide], BrepBlendRunOutKind.Round, [radius], out var plans)).IsTrue();
        var plan = plans.Single();
        var round = (BrepBlendRunOutSection.Round)plan.Section;

        // The near cap runs along positive Y from the guide. The side runs along (tilt, 1) in YZ.
        var angle = Math.PI / 2 - Math.Atan(tilt);
        var sideLength = double.Hypot(tilt, 1);
        var cosine = tilt / sideLength;
        var sine = 1 / sideLength;
        var expectedReach = radius / Math.Tan(angle / 2);
        await Assert.That(plan.Reach).IsEqualTo(expectedReach).Within(geometryTolerance);
        if (tilt == 0)
        {
            await Assert.That(plan.Reach).IsEqualTo(radius);
            await Assert.That(round.SweepRadians).IsEqualTo(-Math.PI / 2);
        }
        await Assert.That(round.Center).IsEqualTo(new Point2d(plan.Reach, radius));
        await Assert.That(round.FirstContact).IsEqualTo(new Point2d(plan.Reach, 0));
        await Assert.That(round.SecondContact.DistanceTo(new(plan.Reach * cosine, plan.Reach * sine))).IsLessThan(geometryTolerance);
        await Assert.That(round.StartRadians).IsEqualTo(-Math.PI / 2);
        await Assert.That(round.SweepRadians).IsEqualTo(angle - Math.PI).Within(geometryTolerance);

        var arc = new ProfileArc(round.Center, round.Radius, round.StartRadians, round.SweepRadians);
        await Assert.That(arc.Start.DistanceTo(round.FirstContact)).IsLessThan(roundoff);
        await Assert.That(arc.End.DistanceTo(round.SecondContact)).IsLessThan(roundoff);
        var endRadius = round.SecondContact.OffsetFrom(round.Center);
        await Assert.That(endRadius.Length).IsEqualTo(radius).Within(roundoff);
        await Assert.That(endRadius.Dot(new(cosine, sine))).IsEqualTo(0).Within(geometryTolerance);

        var strip = plan.Reach * .1;
        await CheckChartPoint(round.BehindSecond, round.SecondContact.Along(new(-sine, cosine), strip));
        await CheckChartPoint(round.BehindCorner, new(-sine * strip, (cosine - 1) * strip));
        await CheckChartPoint(round.BehindFirst, new(plan.Reach, -strip));
        var midAngle = round.StartRadians + round.SweepRadians / 2;
        var face = plan.Frame.ToLocal(plan.FacePoint);
        await CheckChartPoint(new(face.X, face.Y), round.Center.Along(new(Math.Cos(midAngle), Math.Sin(midAngle)), radius));
    }

    /// <summary>Checks the independent vertex, edge, face, and body contributions to the prism stations.</summary>
    [Test]
    public async Task Should_size_the_prism_from_local_tolerance_boxes()
    {
        const double vertexZone = .75;
        const double edgeZone = .625;
        const double faceZone = .375;
        const double setback = 1;
        var bar = CreateCurvedEndBar();
        var selected = Pick(bar, new(BarEnd / 2, -5, 10));
        var edge = Pick(bar, new(BarEnd / 2, 5, 0));
        var vertex = Array.FindIndex(bar.Vertices.ToArray(), v => v.Point == new Point3d(0, -5, 0));
        var face = Enumerable.Range(0, bar.Faces.Length).Single(i => !bar.GetFace(new(i)).Surface.IsPlanar());
        var record = BrepConverter.ToRecord(bar);
        var marked = BrepConverter.ToKernel(record with
        {
            Vertices = record.Vertices.SetItem(vertex, record.Vertices[vertex] with { Tolerance = vertexZone }),
            Edges = record.Edges.SetItem(edge.Index, record.Edges[edge.Index] with { Tolerance = edgeZone }),
            Faces = record.Faces.SetItem(face, record.Faces[face] with { Tolerance = faceZone }),
        }, validateTopology: true);

        foreach (var bodyZone in new[] { .015625, .03125 })
        {
            var source = marked.WithTolerance(bodyZone);
            await Assert.That(source.TryPlanBlendRunOut([selected], BrepBlendRunOutKind.Chamfer, [setback], out var plans)).IsTrue();
            var plan = plans.Single();

            // The marked left vertex controls all lower extents. The curved face controls
            // max X and Z, while the marked bottom edge controls max Y through its faces.
            var size = new Vector3d(20 + faceZone + vertexZone + bodyZone,
                10 + edgeZone + vertexZone + 2 * bodyZone, 10 + faceZone + vertexZone + bodyZone).Length;
            var past = size + BarEnd + setback;
            await Assert.That(plan.From).IsEqualTo(-past).Within(1e-12);
            await Assert.That(plan.To).IsEqualTo(BarEnd + past).Within(1e-12);
            await Assert.That(plan.Tolerance).IsEqualTo(size * 1e-9).Within(1e-15);
        }
    }

    /// <summary>Refuses a selection whose otherwise valid supporting lines are within the combined reaches.</summary>
    [Test]
    public async Task Should_refuse_two_individually_valid_sections_with_overlapping_reaches()
    {
        var bar = CreateCurvedEndBar();
        var first = Pick(bar, new(BarEnd / 2, -5, 10));
        var second = Pick(bar, new(BarEnd / 2, 5, 10));
        const double firstSize = 4.75;
        const double secondSize = 5.25;

        await Assert.That(bar.TryPlanBlendRunOut([first], BrepBlendRunOutKind.Chamfer, [firstSize], out _)).IsTrue();
        await Assert.That(bar.TryPlanBlendRunOut([second], BrepBlendRunOutKind.Chamfer, [secondSize], out _)).IsTrue();
        await Assert.That(bar.TryPlanBlendRunOut([first, second], BrepBlendRunOutKind.Chamfer, [firstSize, secondSize], out var plans)).IsFalse();
        await Assert.That(plans).IsEmpty();
    }

    /// <summary>Refuses a flat-ended corner and a curved-ended corner whose side is narrower than the blend.</summary>
    [Test]
    public async Task Should_require_a_curved_end_and_room_for_the_contact_lines()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var flat = Pick(box, new(5, 0, 10));
        await Assert.That(box.TryGetStraightWedge(flat, out _)).IsTrue();
        await Assert.That(box.TryPlanBlendRunOut([flat], BrepBlendRunOutKind.Round, [1], out var flatPlans)).IsFalse();
        await Assert.That(flatPlans).IsEmpty();

        var bar = CreateCurvedEndBar();
        var edge = Pick(bar, new(BarEnd / 2, -5, 10));
        await Assert.That(bar.TryGetStraightWedge(edge, out _)).IsTrue();
        await Assert.That(bar.TryPlanBlendRunOut([edge], BrepBlendRunOutKind.Round, [11], out var widePlans)).IsFalse();
        await Assert.That(widePlans).IsEmpty();
    }

    /// <summary>Checks both sides of the native tangent continuation limit on the same curved-end profile.</summary>
    [Test]
    [Arguments(.005, false)]
    [Arguments(.015, true)]
    public async Task Should_refuse_a_near_tangent_curved_continuation(double angle, bool accepted)
    {
        var bar = CreateTangentEndBar(angle);
        var edge = Pick(bar, new(5, 0, 10));

        await Assert.That(bar.TryGetStraightWedge(edge, out _)).IsTrue();
        await Assert.That(Math.Cos(angle) >= .99996).IsEqualTo(!accepted);
        await Assert.That(bar.TryPlanBlendRunOut([edge], BrepBlendRunOutKind.Chamfer, [.75], out var plans)).IsEqualTo(accepted);
        await Assert.That(plans.Length).IsEqualTo(accepted ? 1 : 0);
    }

    /// <summary>Checks the pinned left-limit choice at the lower restriction of a neighboring spline edge.</summary>
    [Test]
    public async Task Should_read_the_left_tangent_at_the_start_of_a_restricted_neighbor()
    {
        const double angle = .015;
        var bar = CreateTangentEndBar(angle);
        var selected = Pick(bar, new(5, 0, 10));
        await Assert.That(bar.TryGetStraightWedge(selected, out var wedge)).IsTrue();
        await Assert.That(bar.TryPlanBlendRunOut([selected], BrepBlendRunOutKind.Chamfer, [.75], out _)).IsTrue();

        var joint = wedge.Start.X > wedge.End.X ? wedge.StartVertex : wedge.EndVertex;
        var point = bar.GetVertex(joint).Point;
        var edges = bar.Edges.ToArray();
        var arc = new BrepEdgeId(Enumerable.Range(0, edges.Length).Single(i =>
            edges[i].Curve is BSplineCurve { Weights.Length: > 0 } && (edges[i].StartVertex == joint || edges[i].EndVertex == joint)));
        var source = edges[arc.Index];
        var reverse = source.StartVertex != joint;
        var active = ((BSplineCurve)source.Curve).Extract(source.Interval).Reparameterize(new(1, 2));
        var prefix = Line(point.Along(new(1, 0, 0), -1), point);
        var restricted = BSplineCurve.Join([new(prefix), new(active, reverse)])!;
        edges[arc.Index] = source with
        {
            Curve = restricted,
            Interval = new(1, 2),
            StartVertex = joint,
            EndVertex = reverse ? source.StartVertex : source.EndVertex,
        };
        var loops = bar.Loops.ToArray();
        if (reverse)
            for (var i = 0; i < loops.Length; i++)
            {
                var loop = loops[i];
                loops[i] = new(Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).Select(trim => trim.Edge != arc ? trim : trim with
                {
                    IsReversed = !trim.IsReversed,
                    ParameterCurve = new NormalizedCurveSpan(trim.ParameterCurve, 1, 0),
                }).ToArray(), loop.Vertex);
            }
        var trimmed = new Brep(bar.Vertices.ToArray(), edges, loops, bar.Faces.ToArray(), bar.Shells.ToArray(), bar.Regions.ToArray());

        await Assert.That(restricted.EvaluateWithDerivative(1, SplineKnotSide.Left).Derivative.TryGetLengthAndDirection(out _, out var left))
            .IsTrue();
        await Assert.That(restricted.EvaluateWithDerivative(1, SplineKnotSide.Right).Derivative.TryGetLengthAndDirection(out _, out var right))
            .IsTrue();
        await Assert.That(left.X).IsEqualTo(1).Within(1e-12);
        await Assert.That(right.X).IsEqualTo(Math.Cos(angle)).Within(1e-12);
        await Assert.That(trimmed.CheckTopology()).IsEmpty();
        await Assert.That(trimmed.TryGetStraightWedge(selected, out _)).IsTrue();
        await Assert.That(trimmed.TryPlanBlendRunOut([selected], BrepBlendRunOutKind.Chamfer, [.75], out var plans)).IsFalse();
        await Assert.That(plans).IsEmpty();
    }

    /// <summary>Refuses malformed selections without exposing a partial result and propagates cancellation.</summary>
    [Test]
    public async Task Should_refuse_invalid_sizes_and_observe_cancellation()
    {
        var bar = CreateCurvedEndBar();
        var edge = Pick(bar, new(BarEnd / 2, -5, 10));
        await Assert.That(bar.TryPlanBlendRunOut([], BrepBlendRunOutKind.Chamfer, [], out var empty)).IsFalse();
        await Assert.That(empty).IsEmpty();
        await Assert.That(bar.TryPlanBlendRunOut([edge], BrepBlendRunOutKind.Chamfer, [1, 2], out _)).IsFalse();
        foreach (var size in new[] { 0, -1, double.NaN, double.PositiveInfinity })
        {
            await Assert.That(bar.TryPlanBlendRunOut([edge], BrepBlendRunOutKind.Chamfer, [size], out var plans)).IsFalse();
            await Assert.That(plans).IsEmpty();
        }
        await Assert.That(() => bar.TryPlanBlendRunOut([edge], BrepBlendRunOutKind.Round, [1], out _, new(canceled: true)))
            .Throws<OperationCanceledException>();
    }

    private static Brep CreateCurvedEndBar(double tilt = 0)
    {
        // The one-ended box/cylinder intersection in pinned fork_4a58f3d_round_ending_on_a_cylinder.rs.
        var angle = Math.Asin(.25);
        var circle = new Circle3d(Frame3d.Identity, 20);
        return BrepPrimitives.CreateLinearSweep([
            Line(new(0, -5, 0), new(BarEnd, -5, 0)),
            new CircularArc3d(circle, -angle, angle).ToBSplineCurve(),
            Line(new(BarEnd, 5, 0), new(0, 5, 0)),
            Line(new(0, 5, 0), new(0, -5, 0)),
        ], new(0, tilt, 1), 10);
    }

    private static Brep CreateTangentEndBar(double angle)
    {
        var (sin, cos) = Math.SinCos(angle);
        var center = new Vector3d(10 - 2 * sin, 2 * cos, 0);
        var arc = new CircularArc3d(new(Frame3d.Identity.Translate(center), 2), angle - Math.PI / 2, 0).ToBSplineCurve();
        var upperLeft = new Point3d(0, 5, 0);
        return BrepPrimitives.CreateLinearSweep([
            Line(default, new(10, 0, 0)),
            arc,
            Line(arc.Evaluate(arc.DomainEnd), upperLeft),
            Line(upperLeft, default),
        ], new(0, 0, 1), 10);
    }

    private static BSplineCurve Line(Point3d start, Point3d end) => new LineSegment3d(start, end).ToBSplineCurve();

    private static BrepEdgeId Pick(Brep body, Point3d midpoint) => new(Enumerable.Range(0, body.Edges.Length).Single(i =>
    {
        var edge = body.GetEdge(new(i));
        return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length < 1e-8;
    }));

    private static async Task CheckPoint(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-12);

    private static async Task CheckChartPoint(Point2d actual, Point2d expected) =>
        await Assert.That(actual.DistanceTo(expected)).IsLessThan(1e-12);
}
