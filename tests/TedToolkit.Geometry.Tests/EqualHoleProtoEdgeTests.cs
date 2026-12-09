using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class EqualHoleProtoEdgeTests
{
    [Test]
    [Arguments(3.92e-4, 5e-3, true, false)]
    [Arguments(8.5e-3, 5e-3, true, true)]
    [Arguments(8.5e-3, 5e-3, false, false)]
    [Arguments(1.5e-5, 1e-5, true, false)]
    public async Task Should_match_the_native_two_branch_rule(double apart, double ball, bool sameSources, bool separate)
    {
        // topology/proto_topology/p1.rs::two_curves_closer_than_the_end_vertex_balls_are_one_edge
        const double tolerance = 5e-6;
        var graph = new ProtoTopologyManager(.01, tolerance);
        var start = graph.AddVertex(new(-1.5, -apart / 2, 0), ball);
        var end = graph.AddVertex(new(1.5, -apart / 2, 0), ball);
        var first = FaceContact();
        var second = FaceContact();
        var original = graph.FindOrAddEdge(Edge(0, new(first, second)));
        var incoming = graph.FindOrAddEdge(Edge(-apart, new(first, sameSources ? second : FaceContact())));

        await Assert.That(incoming.IsNew).IsEqualTo(separate);
        await Assert.That(incoming.Edge != original.Edge).IsEqualTo(separate);
        await Assert.That(graph.GetIncidentEdges(start).Length).IsEqualTo(separate ? 2 : 1);
        await Assert.That(graph.GetVertex(start).Tolerance).IsEqualTo(ball);
        await Assert.That(graph.GetVertex(end).Tolerance).IsEqualTo(ball);

        ProtoEdge Edge(double y, ProtoEdgeSources sources)
        {
            var circle = new Circle3d(Frame3d.Identity.Translate(new(0, y, 0)), 1.5);
            var arc = new CircularArc3d(circle, Math.PI, Math.Tau);
            return new(arc, new(Math.PI, Math.Tau), start, end)
            {
                Tolerance = tolerance,
                Definition = new(tolerance, sources),
            };
        }
    }

    [Test]
    [Arguments(-1e-5)]
    [Arguments(-2e-5)]
    public async Task Should_preserve_both_prepared_wall_branches_of_the_native_crossing_holes(double offset)
    {
        const double radius = .9;
        var (first, second) = CreateCrossingHoles(offset, radius);
        var tolerance = Math.Max(first.Tolerance, second.Tolerance);
        var raw = first.IntersectBoundary(Wall(first), second, Wall(second), tolerance);
        await Assert.That(raw.Curves.Length).IsEqualTo(2);

        var result = ProtoTopologyManager.IntersectBodyFaces(first, second, tolerance, applyBooleanStripRules: true);
        var a = Wall(result.First);
        var b = Wall(result.Second);
        var graph = result.Topology;
        var cuts = result.Edges.Select(graph.GetEdge).Where(edge => edge.Definition?.Sources is { } sources &&
            IsFace(sources.First, result.First, a) && IsFace(sources.Second, result.Second, b)).ToArray();
        await Assert.That(cuts.Length).IsEqualTo(2);
        var left = cuts[0];
        var right = cuts[1];
        var leftEnds = new[] { (left.Start, left.StartDefinition), (left.End, left.EndDefinition) };
        var rightEnds = new[] { (right.Start, right.StartDefinition), (right.End, right.EndDefinition) };
        await Assert.That(leftEnds.SequenceEqual(rightEnds) || leftEnds.SequenceEqual(rightEnds.Reverse())).IsTrue();
        await Assert.That(left.Start).IsNotNull();
        await Assert.That(left.End).IsNotNull();
        await Assert.That(left.Start != left.End).IsTrue();
        await Assert.That(graph.GetVertex(left.Start!.Value).Tolerance).IsEqualTo(tolerance);
        await Assert.That(graph.GetVertex(left.End!.Value).Tolerance).IsEqualTo(tolerance);
        var separation = left.Curve.Evaluate(left.Interval.Midpoint).OffsetFrom(right.Curve.Evaluate(right.Interval.Midpoint)).Length;
        await Assert.That(separation).IsEqualTo(2 * Math.Sqrt(2 * radius * -offset - offset * offset)).Within(1e-8);
    }

    /// <summary>Keeps both wall traces simple through the short chart interval between the cylinder knots.</summary>
    [Test]
    [Arguments(-1e-5)]
    [Arguments(-2e-5)]
    public async Task Should_intersect_the_offset_hole_walls_without_a_parameter_curve_self_contact(double offset)
    {
        var (first, second) = CreateCrossingHoles(offset, .9);
        var firstWall = Wall(first);
        var secondWall = Wall(second);
        var tolerance = Math.Max(first.Tolerance, second.Tolerance);
        var result = first.IntersectBoundary(firstWall, second, secondWall, tolerance);
        await Assert.That(result.Curves.Length).IsEqualTo(2);

        var firstResolution = FaceUvRegion.ReadResolution(first.GetFace(firstWall).Surface.ActiveSurfaceBounds);
        var secondResolution = FaceUvRegion.ReadResolution(second.GetFace(secondWall).Surface.ActiveSurfaceBounds);
        foreach (var section in result.Curves.ToArray())
        {
            var firstTrim = BrepCurveGeometry.ToBoundedSpline((ICurve3d)section.FirstParameters, section.Interval, tolerance);
            var secondTrim = BrepCurveGeometry.ToBoundedSpline((ICurve3d)section.SecondParameters, section.Interval, tolerance);
            var firstSelf = firstTrim.IntersectSelf(firstResolution);
            var secondSelf = secondTrim.IntersectSelf(secondResolution);
            await Assert.That(firstSelf.Points.Length + firstSelf.LinearOverlaps.Length + firstSelf.CurvedOverlaps.Length).IsEqualTo(0);
            await Assert.That(secondSelf.Points.Length + secondSelf.LinearOverlaps.Length + secondSelf.CurvedOverlaps.Length).IsEqualTo(0);
        }
    }

    /// <summary>Traces both ellipse planes at the aligned crossing without a UV curve crossing itself.</summary>
    [Test]
    public async Task Should_trace_four_simple_ellipse_branches_when_the_hole_axes_align()
    {
        var (first, second) = CreateCrossingHoles(0, .9);
        var a = Wall(first);
        var b = Wall(second);
        var tolerance = Math.Max(first.Tolerance, second.Tolerance);
        var result = first.IntersectBoundary(a, second, b, tolerance);
        var signs = new List<int>();

        await Assert.That(result.Curves.Length).IsEqualTo(4);
        foreach (var section in result.Curves.ToArray())
        {
            var middle = section.Curve.Evaluate(section.Interval.Midpoint);
            var sign = Math.Sign(middle.Y * (middle.Z - 2.25));
            signs.Add(sign);
            var residual = Enumerable.Range(1, 31).Max(i =>
            {
                var point = section.Curve.Evaluate(section.Interval.Evaluate(i / 32d));
                return Math.Abs(point.Z - 2.25 - sign * point.Y);
            });
            await Assert.That(residual).IsLessThanOrEqualTo(tolerance);
            await Assert.That(IsSimple(section.FirstParameters, section.Interval, first.GetFace(a))).IsTrue();
            await Assert.That(IsSimple(section.SecondParameters, section.Interval, second.GetFace(b))).IsTrue();
        }
        await Assert.That(signs.Order().SequenceEqual(new[] { -1, -1, 1, 1 })).IsTrue();

        bool IsSimple(ICurve2d uv, ParameterInterval interval, BrepFace face)
        {
            var resolution = FaceUvRegion.ReadResolution(face.Surface.ActiveSurfaceBounds);
            var info = BrepCurveGeometry.ToBoundedSpline((ICurve3d)uv, interval, tolerance).IntersectSelf(resolution);
            return info.Points.Length == 0 && info.LinearOverlaps.Length == 0 && info.CurvedOverlaps.Length == 0;
        }
    }

    /// <summary>Validates the ordinary Difference and its portable boundary on both sides of the hole-axis alignment.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(-1e-7)]
    [Arguments(-1e-6)]
    [Arguments(-5e-6)]
    [Arguments(-1e-5)]
    [Arguments(-2e-5)]
    [Arguments(1e-5)]
    [Arguments(-1e-4)]
    [Arguments(1e-3)]
    public async Task Should_validate_the_difference_boundary_for_equal_crossing_holes(double offset)
    {
        const double radius = .9;
        var (first, second) = CreateCrossingHoles(offset, radius);
        var cut = Brep.Boolean(first, second, BrepBooleanOperation.Difference);
        var volume = 25 * 20.9 * 4.5 - Math.PI * radius * radius * (4.5 + 20.9) + 16d / 3 * Math.Pow(radius, 3);

        await Assert.That(cut.IsManifoldSolid).IsTrue();
        await Assert.That(cut.CheckBrep(BrepValidationLevel.Full).Findings.ToArray()).IsEmpty();
        await Assert.That(cut.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(cut.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-7 * volume);

        var portable = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(first), BrepConverter.ToRecordWithRadialUses(second),
            BrepBooleanOperation.Difference);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var opened = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(opened.CheckBrep(BrepValidationLevel.Full).Findings.ToArray()).IsEmpty();
        await Assert.That(opened.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(opened.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-7 * volume);
    }

    private static (Brep First, Brep Second) CreateCrossingHoles(double offset, double radius)
    {
        // solidcore-ops/tests/boolean.rs::a_hole_whose_axis_misses_an_equal_crossing_holes_by_a_hair_cuts
        var block = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, -10.45, 0)), 25, 20.9, 4.5);
        var alongZ = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(12.5, 0, -1)), radius, 6.5);
        var drilled = Brep.Boolean(block, alongZ, BrepBooleanOperation.Difference);
        if (!Frame3d.TryCreateFromStep(new(12.5 + offset, -11.45, 2.25), new(0, 1, 0), new(1, 0, 0), out var frame))
            throw new InvalidOperationException("The crossing-hole tool needs an orthogonal frame.");
        var rim = new CircularArc3d(new Circle3d(frame, radius), 0, Math.Tau);
        var tool = BrepPrimitives.CreateExtrusion([rim], new(0, 1, 0), 22.9);
        return Brep.MatchBooleanOperandTolerances(drilled, tool);
    }

    private static BrepFaceId Wall(Brep body) => Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
        .Single(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel ||
            body.GetFace(id).Surface.RecognizeAnalyticSupport(torusClearance: 0) is CylinderSurface3d);

    private static bool IsFace(ProtoBoundaryContact contact, Brep body, BrepFaceId face) =>
        ReferenceEquals(contact.Body, body) && contact.IsOnFace && contact.Witness.Face == face;

    private static ProtoBoundaryContact FaceContact()
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(-2, -2, 0)), 4, 4);
        return new(body, new(default, 0, face: new(0)));
    }
}
