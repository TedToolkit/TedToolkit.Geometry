namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    private const double Radius = .5;

    [Test]
    public async Task Should_match_native_circular_sections_from_topology()
    {
        var native = await SolidCoreReference.ReadObservations("rolling_ball_spines", "TEDTOOLKIT_ROLLING_BALL_SPINES_REFERENCE");
        foreach (var (key, body, ring) in new[]
        {
            ("box", BrepPrimitives.CreateBox(Frame3d.Identity, 7, 5, 4), false),
            ("convex-rim", BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4), true),
            ("concave-rim", CreateShoulder(), true),
        })
        {
            var id = FindEdge(body, p => Math.Abs(p.Z - 4) < 1e-10 &&
                (ring ? Math.Abs(Radial(p) - 3) < 1e-10 : Math.Abs(p.Y) < 1e-10), ring);
            var edge = body.GetEdge(id);
            await Assert.That(body.TryTraceRollingBallSpine(id, Radius, out var traced)).IsTrue().Because(key);
            var measurements = native[key];
            await Assert.That(measurements.Length).IsEqualTo(18).Because(key);
            double[] fractions = [.21, .46, .73];
            for (var station = 0; station < fractions.Length; station++)
            {
                var t = edge.Interval.Evaluate(fractions[station]);
                await Assert.That(traced!.TryEvaluate(t, out var sample)).IsTrue().Because(key);
                var first = sample.FirstContact;
                var second = sample.SecondContact;
                if (first.Z > second.Z)
                    (first, second) = (second, first);
                double[] actual = [Across(sample.Center), sample.Center.Z, Across(first), first.Z, Across(second), second.Z];
                for (var i = 0; i < actual.Length; i++)
                    await Assert.That(Math.Abs(actual[i] - measurements[actual.Length * station + i])).IsLessThan(1e-8)
                        .Because($"{key} section {station} coordinate {i}");
            }

            double Across(Point3d point) => ring ? Radial(point) : point.Y;
        }
    }

    [Test]
    public async Task Should_trace_box_centerline_and_both_rails_from_the_edge()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 7, 5, 4);
        var id = FindEdge(body, p => Math.Abs(p.Y) < 1e-10 && Math.Abs(p.Z - 4) < 1e-10, closed: false);
        var edge = body.GetEdge(id);
        await Assert.That(body.TryTraceRollingBallSpine(id, Radius, out var traced)).IsTrue();
        var spine = traced!;
        await Assert.That(spine.Edge).IsEqualTo(id);
        await Assert.That(spine.IsClosed).IsFalse();
        foreach (var fraction in new[] { 0, .037, .5, .911, 1 })
        {
            var t = edge.Interval.Evaluate(fraction);
            var source = edge.Curve.Evaluate(t);
            await Assert.That(spine.TryEvaluate(t, out var station)).IsTrue();
            await AssertPoint(station.Center, new(source.X, .5, 3.5), "box center");
            var contacts = new[] { station.FirstContact, station.SecondContact }.OrderBy(p => p.Y).ToArray();
            await AssertPoint(contacts[0], new(source.X, 0, 3.5), "box wall rail");
            await AssertPoint(contacts[1], new(source.X, .5, 4), "box cap rail");
            await AssertContacts(body, spine, station);
            var jet = spine.EvaluateJet(t, SplineKnotSide.Right);
            await Assert.That(jet.SecondDerivative.Length).IsLessThan(1e-9);
            await Assert.That(jet.FirstDerivative.Subtract(edge.Curve.EvaluateJet(t, SplineKnotSide.Right).FirstDerivative).Length)
                .IsLessThan(1e-9);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_close_convex_or_concave_circle_with_the_correct_material_side(bool concave)
    {
        var body = concave ? CreateShoulder() : BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4);
        var id = FindEdge(body, p => Math.Abs(p.Z - 4) < 1e-10 && Math.Abs(Radial(p) - 3) < 1e-10, closed: true);
        var edge = body.GetEdge(id);
        await Assert.That(body.TryTraceRollingBallSpine(id, Radius, out var traced)).IsTrue();
        var spine = traced!;
        await Assert.That(spine.IsClosed).IsTrue();
        var offset = concave ? Radius : -Radius;
        foreach (var fraction in new[] { 0, .013, .125, .25, .329, .5, .711, .945, 1 })
        {
            var t = edge.Interval.Evaluate(fraction);
            var side = fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var source = edge.Curve.EvaluateJet(t, side);
            var radial = source.Position.OffsetFrom(new(0, 0, 4)).Scale(1d / 3);
            await Assert.That(spine.TryEvaluate(t, out var station, side)).IsTrue();
            await AssertPoint(station.Center, new Point3d(0, 0, 4 + offset).Along(radial, 3 + offset), "ring center");
            var contacts = new[] { station.FirstContact, station.SecondContact }.OrderBy(p => Math.Abs(p.Z - 4)).ToArray();
            await AssertPoint(contacts[0], new Point3d(0, 0, 4).Along(radial, 3 + offset), "ring cap rail");
            await AssertPoint(contacts[1], new Point3d(0, 0, 4 + offset).Along(radial, 3), "ring wall rail");
            await AssertContacts(body, spine, station);
            var jet = spine.EvaluateJet(t, side);
            var scale = (3 + offset) / 3;
            await Assert.That(jet.FirstDerivative.Subtract(source.FirstDerivative.Scale(scale)).Length).IsLessThan(1e-7);
            await Assert.That(jet.SecondDerivative.Subtract(source.SecondDerivative.Scale(scale)).Length).IsLessThan(1e-6);
        }
        await AssertPoint(spine.Evaluate(spine.DomainStart), spine.Evaluate(spine.DomainEnd), "ring seam");
    }

    [Test]
    public async Task Should_reject_a_same_face_seam_and_a_collapsed_rolling_branch()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4);
        var seam = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var uses = body.GetRadialEdgeUses(id);
            return uses.Length == 2 && uses[0].Face == uses[1].Face;
        });
        await Assert.That(body.TryTraceRollingBallSpine(seam, Radius, out var seamSpine)).IsFalse();
        await Assert.That(seamSpine).IsNull();
        var rim = FindEdge(body, p => Math.Abs(p.Z - 4) < 1e-10, closed: true);
        await Assert.That(body.TryTraceRollingBallSpine(rim, 3, out var collapsed)).IsFalse();
        await Assert.That(collapsed).IsNull();
    }

    [Test]
    public async Task Should_continue_the_radius_at_an_acute_edge()
    {
        Point3d a = default, b = new(8, -1.2, 0), c = new(8, 1.2, 0);
        BSplineCurve[] profile = [new LineSegment3d(a, b).ToBSplineCurve(), new LineSegment3d(b, c).ToBSplineCurve(),
            new LineSegment3d(c, a).ToBSplineCurve()];
        var body = BrepPrimitives.CreateLinearSweep(profile, new(0, 0, 1), 4);
        var id = FindEdge(body, p => Radial(p) < 1e-10, closed: false);
        var edge = body.GetEdge(id);
        await Assert.That(body.TryTraceRollingBallSpine(id, Radius, out var traced)).IsTrue();
        var t = edge.Interval.Evaluate(.33);
        await Assert.That(traced!.TryEvaluate(t, out var station)).IsTrue();
        var expected = new Point3d(Radius * double.Hypot(8, 1.2) / 1.2, 0, edge.Curve.Evaluate(t).Z);
        await AssertPoint(station.Center, expected, "acute wedge bisector");
        await AssertContacts(body, traced, station);
    }

    [Test]
    public async Task Should_trace_the_parallel_curve_of_an_elliptic_rim()
    {
        var (body, id) = CreateEllipticRim();
        var edge = body.GetEdge(id);
        await Assert.That(body.TryTraceRollingBallSpine(id, Radius, out var traced)).IsTrue();
        var spine = traced!;
        await Assert.That(spine.IsClosed).IsTrue();
        const double h = 1e-5;
        foreach (var fraction in new[] { .02, .17, .23, .39, .62, .81, .96 })
        {
            var t = edge.Interval.Evaluate(fraction);
            var point = edge.Curve.Evaluate(t);
            var gradient = new Vector3d(point.X / 9, point.Y / 4, 0);
            var center = point.Along(gradient.Divide(gradient.Length), -Radius).Along(new(0, 0, 1), -Radius);
            await Assert.That(spine.TryEvaluate(t, out var sample)).IsTrue();
            await AssertPoint(sample.Center, center, "elliptic center");
            await AssertContacts(body, spine, sample);
            var jet = spine.EvaluateJet(t, SplineKnotSide.Right);
            await Assert.That(spine.TryEvaluate(t - h, out var before)).IsTrue();
            await Assert.That(spine.TryEvaluate(t + h, out var after)).IsTrue();
            var velocity = after.Center.OffsetFrom(before.Center).Divide(2 * h);
            var acceleration = after.Derivative.Subtract(before.Derivative).Divide(2 * h);
            await Assert.That(velocity.Subtract(jet.FirstDerivative).Length).IsLessThan(1e-6);
            await Assert.That(acceleration.Subtract(jet.SecondDerivative).Length).IsLessThan(1e-5);
        }
        await Assert.That(body.TryTraceRollingBallSpine(id, 1.4, out var singular)).IsFalse();
        await Assert.That(singular).IsNull();
    }

    [Test]
    public async Task Should_match_native_elliptic_preview_sections_at_the_same_rail_points()
    {
        var native = await SolidCoreReference.ReadObservations("rolling_ball_spines", "TEDTOOLKIT_ROLLING_BALL_SPINES_REFERENCE");
        var (body, id) = CreateEllipticRim();
        await Assert.That(body.TryTraceRollingBallSpine(id, Radius, out var traced)).IsTrue();
        var values = native["elliptic-rim"];
        await Assert.That(values.Length).IsEqualTo(27);
        for (var i = 0; i < values.Length; i += 9)
        {
            var center = Read(i);
            var wall = Read(i + 3);
            var cap = Read(i + 6);
            var source = body.ClosestPointOnEdge(id, wall with { Z = 4 }, 1e-9);
            await Assert.That(source.HasValue).IsTrue();
            await Assert.That(traced!.TryEvaluate(source!.Value.EdgeParameter!.Value, out var station)).IsTrue();
            var first = station.FirstContact;
            var second = station.SecondContact;
            if (first.Z > second.Z)
                (first, second) = (second, first);
            await Assert.That(station.Center.OffsetFrom(center).Length).IsLessThan(2e-6);
            await Assert.That(first.OffsetFrom(wall).Length).IsLessThan(2e-6);
            await Assert.That(second.OffsetFrom(cap).Length).IsLessThan(2e-6);
        }

        Point3d Read(int i) => new(values[i], values[i + 1], values[i + 2]);
    }

    private static (Brep, BrepEdgeId) CreateEllipticRim()
    {
        var ellipse = new Ellipse3d(Frame3d.Identity, 3, 2).ToBSplineCurve();
        var body = BrepPrimitives.CreateLinearSweep([ellipse], new(0, 0, 1), 4);
        return (body, FindEdge(body, p => Math.Abs(p.Z - 4) < 1e-10, closed: true));
    }

    private static Brep CreateShoulder()
    {
        Point3d[] points = [new(0, 0, 0), new(6, 0, 0), new(6, 0, 4),
            new(3, 0, 4), new(3, 0, 8), new(0, 0, 8)];
        var profile = new BSplineCurve[points.Length - 1];
        for (var i = 0; i < profile.Length; i++)
            profile[i] = new LineSegment3d(points[i], points[i + 1]).ToBSplineCurve();
        return BrepPrimitives.CreateRotationalSweep(profile, default, new(0, 0, 1), 360);
    }

    private static BrepEdgeId FindEdge(Brep body, Func<Point3d, bool> match, bool closed) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return (edge.StartVertex == edge.EndVertex) == closed &&
                match(edge.Curve.Evaluate(edge.Interval.Evaluate(.25))) && match(edge.Curve.Evaluate(edge.Interval.Evaluate(.75)));
        });

    private static double Radial(Point3d point) => double.Hypot(point.X, point.Y);

    private static async Task AssertContacts(Brep body, RollingBallSpine3d spine, RollingBallSpineSample station)
    {
        await Check(spine.FirstFace, station.FirstParameters, station.FirstContact);
        await Check(spine.SecondFace, station.SecondParameters, station.SecondContact);

        async Task Check(BrepFaceId id, Point2d uv, Point3d point)
        {
            var face = body.GetFace(id);
            var offset = station.Center.OffsetFrom(point);
            await Assert.That(Math.Abs(offset.Length - Radius)).IsLessThan(1e-9);
            var difference = face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point);
            await Assert.That(difference.Length).IsLessThan(1e-8);
            await Assert.That(face.Surface.TryEvaluateNormal(uv.X, uv.Y, out var normal)).IsTrue();
            await Assert.That(normal.Cross(offset).Length).IsLessThan(1e-8);
            await Assert.That(Math.Abs(offset.Dot(station.Derivative))).IsLessThan(1e-7);
        }
    }

    private static async Task AssertPoint(Point3d actual, Point3d expected, string context) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-8).Because(context);
}
