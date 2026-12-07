using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class BoundedRoundSpineTests
{
    private const double Radius = .7;

    [Test]
    [Arguments("cylinder-sector")]
    [Arguments("cone-sector")]
    public async Task Should_exchange_a_clipped_round_with_its_extended_contact_chart(string key)
    {
        var (body, _, onGuide) = CreateSector(key);
        var id = FindSectorEdge(body, onGuide);
        var edge = body.GetEdge(id);
        var range = new ParameterInterval(edge.Interval.Evaluate(.2), edge.Interval.Evaluate(.7));
        await Assert.That(body.TryTraceRollingBallSpine(id, Radius, out var spine)).IsTrue();
        await Assert.That(spine!.TryCreateRoundSheet(3e-4, out var sheet, range)).IsTrue();
        var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(sheet!), validateTopology: true);
        var blend = restored.GetFace(new(0)).ProceduralBlend!;
        await Assert.That(blend.Domain.U).IsEqualTo(range);
        foreach (var fraction in new[] { 0, .28, .71, 1 })
        {
            var parameter = range.Evaluate(fraction);
            await Assert.That(spine.TryEvaluate(parameter, out var sample)).IsTrue();
            await AssertPoint(blend.Evaluate(parameter, 0), sample.FirstContact);
            await AssertPoint(blend.Evaluate(parameter, 1), sample.SecondContact);
        }
    }

    [Test]
    [Arguments("cylinder-sector")]
    [Arguments("cone-sector")]
    [Arguments("sphere-sector")]
    [Arguments("torus-sector")]
    public async Task Should_trace_the_contact_beyond_the_original_wall_chart(string key)
    {
        var native = await SolidCoreReference.ReadObservations("bounded_round_spines", "TEDTOOLKIT_BOUNDED_ROUND_SPINES_REFERENCE");
        var (geometry, sweep, onGuide) = CreateSector(key);
        var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(geometry), validateTopology: true);
        foreach (var body in new[] { geometry, restored })
        {
            var id = FindSectorEdge(body, onGuide);
            await Assert.That(body.TryTraceRollingBallSpine(id, Radius, out var trace)).IsTrue();
            var spine = trace!;
            await Assert.That(spine.IsClosed).IsEqualTo(key == "torus-sector");
            var measurements = native[key];
            await Assert.That(measurements.Length).IsEqualTo(36);
            var edge = body.GetEdge(id);
            for (var i = 0; i < measurements.Length; i += 12)
            {
                var source = ReadPoint(i);
                var parameter = body.ClosestPointOnEdge(id, source, 1e-10)!.Value.EdgeParameter!.Value;
                await Assert.That(spine.TryEvaluate(parameter, out var sample)).IsTrue();
                var wallFirst = sample.FirstContact.Y > sample.SecondContact.Y;
                var wall = wallFirst ? sample.FirstContact : sample.SecondContact;
                var cap = wallFirst ? sample.SecondContact : sample.FirstContact;
                var uv = wallFirst ? sample.FirstParameters : sample.SecondParameters;
                var face = body.GetFace(wallFirst ? spine.FirstFace : spine.SecondFace);
                await AssertPoint(sample.Center, ReadPoint(i + 3));
                await AssertPoint(wall, ReadPoint(i + 6));
                await AssertPoint(cap, ReadPoint(i + 9));
                await Assert.That(Math.Atan2(wall.Y, wall.X)).IsGreaterThan(sweep * Math.PI / 180);
                await Assert.That(OffsetBasisExtension.Domain(face.Surface).Contains(uv)).IsFalse();
                await Assert.That(sample.Center.OffsetFrom(wall).Length).IsEqualTo(Radius).Within(2e-9);
                await Assert.That(sample.Center.OffsetFrom(cap).Length).IsEqualTo(Radius).Within(2e-9);
                var jet = spine.EvaluateJet(parameter, SplineKnotSide.Right);
                var tangent = edge.Curve.EvaluateJet(parameter, SplineKnotSide.Right).FirstDerivative;
                await Assert.That(Math.Abs(sample.Center.OffsetFrom(source).Dot(tangent))).IsLessThan(1e-8);
                var step = 1e-5 * edge.Interval.Length;
                await Assert.That(spine.TryEvaluate(parameter - step, out var before)).IsTrue();
                await Assert.That(spine.TryEvaluate(parameter + step, out var after)).IsTrue();
                var velocity = after.Center.OffsetFrom(before.Center).Divide(2 * step);
                var acceleration = after.Derivative.Subtract(before.Derivative).Divide(2 * step);
                await Assert.That(jet.FirstDerivative.Subtract(velocity).Length).IsLessThan(1e-6 * (1 + velocity.Length));
                await Assert.That(jet.SecondDerivative.Subtract(acceleration).Length).IsLessThan(1e-5 * (1 + acceleration.Length));
            }

            Point3d ReadPoint(int i) => new(measurements[i], measurements[i + 1], measurements[i + 2]);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_recover_a_sphere_or_torus_chart_after_transposition_and_reversal(bool torus)
    {
        var referenceFrame = Frame3d.Identity.Translate(new(7, -12, 3));
        var revolution = torus ? SurfaceOfRevolution3d.CreateTorus(referenceFrame, 8, 3) :
            SurfaceOfRevolution3d.CreateSphere(referenceFrame, 3);
        var source = revolution.WithStepDomain(new(0, -55, 140, 65)).ToBSplineSurface();
        var authored = source.SwapUV().ReverseV().Reparameterize(new Bounds2d(-4, 7, 2, 9));
        var recognized = AnalyticRevolutionExtension.Recognize(authored);
        await Assert.That(recognized).IsNotNull();
        await Assert.That(recognized!.RotationAxis).IsEqualTo(SurfaceParameterAxis.V);
        var extension = OffsetBasisExtension.Create(authored, null, recognized);
        var outside = new Point2d(torus ? 2.3 : -.2, 9.15);
        var grown = extension.PrepareContact(outside);
        await Assert.That(grown.ActiveDomain.Contains(outside)).IsTrue();
        var result = grown.Extended!.Evaluate(outside.X, outside.Y);
        var local = result.OffsetFrom(referenceFrame.Origin);
        var tube = double.Hypot(double.Hypot(local.X, local.Y) - (torus ? 8 : 0), local.Z);
        await Assert.That(tube).IsEqualTo(3).Within(2e-9);
        await AssertPoint(grown.Extended.Evaluate(-1.24, 8.11), authored.Evaluate(-1.24, 8.11));
    }

    [Test]
    public async Task Should_decline_a_control_net_without_a_common_rotation_weight()
    {
        var sector = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 5, 8)
            .WithStepDomain(new(0, 0, 70, 8)).ToBSplineSurface();
        await Assert.That(AnalyticRevolutionExtension.Recognize(sector)).IsNotNull();
        var weights = sector.Weights.ToArray();
        weights[3] *= 1.0001;
        var twistedChart = new BSplineSurface(sector.DegreeU, sector.DegreeV,
            sector.ControlPoints, sector.KnotsU, sector.KnotsV, weights);
        await Assert.That(AnalyticRevolutionExtension.Recognize(twistedChart)).IsNull();
    }

    private static (Brep Geometry, double Sweep, Func<Point3d, bool> OnGuide) CreateSector(string key)
    {
        if (key == "torus-sector")
            return (BrepPrimitives.CreateTorus(Frame3d.Identity, 8, 3, 0, 3), 3,
                p => Math.Abs(double.Hypot(p.X - 8, p.Z) - 3) < 1e-8);
        if (key == "sphere-sector")
        {
            Frame3d.TryCreate(default, new(1, 0, 0), new(0, 0, 1), out var meridian);
            var arc = new CircularArc3d(new(meridian, 5), -Math.PI / 3, Math.PI / 3).ToBSplineCurve();
            var a = arc.ControlPoints[0];
            var b = arc.ControlPoints[^1];
            Point3d baseAxis = new(0, 0, a.Z), topAxis = new(0, 0, b.Z);
            BSplineCurve[] profile = [Segment(baseAxis, a), arc, Segment(b, topAxis), Segment(topAxis, baseAxis)];
            return (BrepPrimitives.CreateRotationalSweep(profile, default, new(0, 0, 1), 3, capEnds: true), 3,
                p => Math.Abs(double.Hypot(p.X, p.Z) - 5) < 1e-8);
        }
        var top = key == "cylinder-sector" ? 5 : 4;
        return (BrepPrimitives.CreateCone(Frame3d.Identity, 5, top, 8, 0, 8), 8,
            p => Math.Abs(p.X - double.Lerp(5, top, p.Z / 8)) < 1e-8);

        static BSplineCurve Segment(Point3d a, Point3d b) => new LineSegment3d(a, b).ToBSplineCurve();
    }

    private static BrepEdgeId FindSectorEdge(Brep body, Func<Point3d, bool> onGuide)
    {
        return Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Single(id =>
        {
            var edge = body.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Evaluate(.21));
            var b = edge.Curve.Evaluate(edge.Interval.Evaluate(.7));
            return IsGuidePoint(a) && IsGuidePoint(b);
        });

        bool IsGuidePoint(Point3d p) => Math.Abs(p.Y) < 1e-10 && p.X > 0 && onGuide(p);
    }

    private static async Task AssertPoint(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(2e-8).Because($"expected {expected}, got {actual}");
}
