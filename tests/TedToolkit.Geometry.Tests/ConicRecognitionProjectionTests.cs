using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ConicRecognitionProjectionTests
{
    private static readonly ParameterInterval FullDomain = new(2, 6);

    /// <summary>Recognizes a complete rational circle without relying on a separate analytic label.</summary>
    [Test]
    [Arguments("full-circle")]
    [Arguments("tilted-circle")]
    public async Task Should_classify_a_certified_closed_spline_as_an_ellipse(string scenario)
    {
        var target = scenario == "tilted-circle" ? TiltedFrame() : Frame3d.Identity.Translate(new(1, -2, .5));
        var curve = MakeConic(2, 2);
        var native = (await CurvatureSampleReference.Read())[$"conic-recognition-{scenario}"];
        await Assert.That(CurveOperations.TryProjectCurveOntoPlane(CurveConverter.ToRecord(curve), FullDomain, target, out var projected)).IsTrue();
        await CompareEllipse(projected!.FullEllipse, native);
        var arc = projected.CertifiedSourceArc!.Value;
        await Assert.That(arc.Circle.Center.OffsetFrom(default).Length).IsLessThan(2e-13);
        await Assert.That(arc.Circle.Radius).IsEqualTo(2d).Within(2e-13);
        await Assert.That(arc.EndAngleRadians).IsEqualTo(Math.Tau);
        await Assert.That(projected.KeepsSourceParameters).IsTrue();
        await Assert.That(UvCurveConverter.ToKernel(projected.Image.Spline).DomainStart).IsEqualTo(2d);
    }

    /// <summary>Verifies the measured angle and endpoints of a trimmed rational arc in both directions.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_recognize_a_directed_partial_circle(bool reverse)
    {
        var native = (await CurvatureSampleReference.Read())["conic-recognition-partial-circle"];
        var curve = MakeConic(2, 2);
        var target = TiltedFrame();
        var domain = new ParameterInterval(2.12, 2.72);
        await Assert.That(curve.TryProjectOntoPlane(domain, target, out var result, new(Reversed: reverse))).IsTrue();
        await Assert.That(result!.FullEllipse).IsNull();
        var arc = result.CertifiedSourceArc!.Value;
        await Assert.That(arc.EndAngleRadians).IsEqualTo(native[4]).Within(2e-10);
        var first = reverse ? 2 : 0;
        var last = reverse ? 0 : 2;
        var projectedFirst = target.DropToPlane(arc.Circle.Evaluate(0));
        var projectedLast = target.DropToPlane(arc.Circle.Evaluate(arc.EndAngleRadians));
        await Assert.That(projectedFirst.DistanceTo(new(native[first], native[first + 1]))).IsLessThan(2e-11);
        await Assert.That(projectedLast.DistanceTo(new(native[last], native[last + 1]))).IsLessThan(2e-11);
    }

    /// <summary>Refuses circular classification when a narrow span leaves the circle between proposal stations.</summary>
    [Test]
    public async Task Should_check_the_intervening_spans_when_all_samples_agree()
    {
        var native = (await CurvatureSampleReference.Read())["conic-recognition-perturbed"];
        var circle = MakeConic(2, 2);
        var refined = circle.InsertKnots([2.125, 2.125, 2.1875, 2.1875]);
        var points = refined.ControlPoints.ToArray();
        var changed = refined.Knots.IndexOf(2.125);
        points[changed] = points[changed] with { Z = .01 };
        var bump = new BSplineCurve(2, points, refined.Knots, refined.Weights);
        var stationGap = 0d;
        for (var i = 0; i <= 16; i++)
        {
            var t = 2 + i / 4d;
            stationGap = Math.Max(stationGap, bump.Evaluate(t).OffsetFrom(circle.Evaluate(t)).Length);
        }
        await Assert.That(stationGap).IsEqualTo(native[1]).Within(2e-13);
        await Assert.That(stationGap).IsLessThan(2e-13);
        await Assert.That(bump.Evaluate(2.15625).Z).IsEqualTo(native[2]).Within(2e-13);
        await Assert.That(native[2]).IsGreaterThan(.004);
        await Assert.That(bump.TryProjectOntoPlane(FullDomain, TiltedFrame(), out var projected)).IsTrue();
        await Assert.That(projected!.CertifiedSourceArc.HasValue).IsEqualTo(native[0] == 1);
        await Assert.That(projected.FullEllipse).IsNull();
    }

    /// <summary>Replays label verification through an edge record while retaining its original spline chart.</summary>
    [Test]
    public async Task Should_classify_only_a_complete_verified_ellipse_label()
    {
        var native = await CurvatureSampleReference.Read();
        var spline = MakeConic(3, 2);
        var definition = CurveConverter.ToRecord(new Ellipse3d(Frame3d.Identity, 3, 2));
        var wrong = CurveConverter.ToRecord(new Ellipse3d(Frame3d.Identity, 4, 2));
        var record = CurveConverter.ToRecord(spline);
        var vertices = new List<VertexRecord>();
        var edges = new List<EdgeRecord>();
        AddEdge(definition, FullDomain);
        AddEdge(definition, new(3, 5));
        AddEdge(wrong, FullDomain);
        AddEdge(((EllipseRecord)definition) with { XRadius = -3 }, FullDomain);
        var body = new BrepRecord(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [], [], [], []);
        var projected = BrepOperations.ProjectEdgesOntoPlane(body, [new(0), new(1), new(2), new(3)], TiltedFrame());
        await CompareEllipse(projected[0]!.FullEllipse, native["conic-recognition-labelled"]);
        await Assert.That(projected[0]!.SourceInterval).IsEqualTo(FullDomain);
        await Assert.That(projected[0]!.KeepsSourceParameters).IsTrue();
        await Assert.That(projected[1]!.FullEllipse.HasValue).IsEqualTo(native["conic-recognition-label-eligibility"][0] == 1);
        // The optional label failed verification in Rust as well. The managed exact spline image still exists.
        await Assert.That(native["conic-recognition-label-eligibility"][1]).IsEqualTo(1d);
        await Assert.That(projected[2]!.FullEllipse).IsNull();
        await Assert.That(projected[2]!.CertifiedSourceArc).IsNull();
        await Assert.That(projected[3]).IsNotNull();
        await Assert.That(projected[3]!.FullEllipse).IsNull();

        void AddEdge(CurveRecord label, ParameterInterval domain)
        {
            var start = spline.Evaluate(domain.Min);
            var end = spline.Evaluate(domain.Max);
            var i = vertices.Count;
            vertices.Add(new(new(start.X, start.Y, start.Z), null));
            vertices.Add(new(new(end.X, end.Y, end.Z), null));
            edges.Add(new(record, domain.Min, domain.Max, i, i + 1, false, null) { CurveLabel = label });
        }
    }

    private static BSplineCurve MakeConic(double a, double b)
    {
        var w = Math.Sqrt(.5);
        return new(2, [new(a, 0, 0), new(a, b, 0), new(0, b, 0), new(-a, b, 0), new(-a, 0, 0),
            new(-a, -b, 0), new(0, -b, 0), new(a, -b, 0), new(a, 0, 0)],
            [2, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 6], [1, w, 1, w, 1, w, 1, w, 1]);
    }

    private static Frame3d TiltedFrame()
    {
        Frame3d.TryCreate(new(1, 2, 3), new(.6, .8, 0), new(-.48, .36, .8), out var frame);
        return frame;
    }

    private static async Task CompareEllipse(PlanarEllipseImage? image, double[] native)
    {
        await Assert.That(image.HasValue).IsTrue();
        var ellipse = image!.Value;
        await Assert.That(ellipse.Center.DistanceTo(new(native[0], native[1]))).IsLessThan(2e-12);
        var major = new Vector2d(native[2], native[3]);
        await Assert.That(ellipse.MajorSemiAxis.Length).IsEqualTo(major.Length).Within(2e-12);
        await Assert.That(ellipse.MinorRadius).IsEqualTo(native[4]).Within(2e-12);
        if (ellipse.MajorSemiAxis.Length - ellipse.MinorRadius > 1e-12)
            await Assert.That(Math.Abs(ellipse.MajorSemiAxis.Dot(major))).IsEqualTo(major.LengthSquared).Within(2e-11);
    }
}
