using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class AnalyticCurveFormTests
{
    private static readonly Coordinate3 Center = new(1.5, -2, .75);
    private static readonly Coordinate3 X = new(Math.Sqrt(.5), Math.Sqrt(.5), 0);
    private static readonly Coordinate3 Y = new(-.6 * Math.Sqrt(.5), .6 * Math.Sqrt(.5), .8);

    [Test]
    public async Task Should_build_quarter_arc_forms_and_keep_the_shared_angular_chart()
    {
        var rust = await ReadRust();
        var frame = CreateFrame();
        var past = .02 * Math.PI / 180;
        (double Start, double End)[] cases =
        [
            (1, 6.5), (-2.5, -2.5 + Math.Tau), (30.02 * Math.PI / 180, Math.Tau + past),
            (Math.PI / 2 - past, 4.5 * Math.PI / 2), (.2, 6.2), (2 * Math.Tau - .6, 2 * Math.Tau + .5),
        ];
        foreach (var name in new[] { "circle", "ellipse" })
        {
            var isCircle = name == "circle";
            CurveRecord label = isCircle ? new CircleRecord(Center, X, Y, 7) : new EllipseRecord(Center, X, Y, 7, 3);
            ICurve3d analytic = isCircle ? new Circle3d(frame, 7) : new Ellipse3d(frame, 7, 3);
            for (var index = 0; index < cases.Length; index++)
            {
                var (start, end) = cases[index];
                var key = $"{name}-{index}";
                var bare = new EdgeRecord(label, start, end, 0, 1, false, new(2, 1)) { Uses = [] };
                var edge = BrepConverter.WithAnalyticEdgeForm(bare);
                var form = (HomogeneousSplineCurveRecord)edge.Curve;
                await Assert.That(form.Degree).IsEqualTo(2);
                await Assert.That(edge.CurveLabel).IsSameReferenceAs(label);
                await Assert.That(edge.MassAttribute).IsEqualTo(bare.MassAttribute);
                await Assert.That(BrepConverter.WithAnalyticEdgeForm(edge)).IsSameReferenceAs(edge);
                await AssertKnotsAndControls(edge, rust[key + "-net"]);
                if (index < 4)
                {
                    await Assert.That(form.Controls.Length).IsEqualTo(11);
                    await Assert.That(form.Knots[0]).IsEqualTo(edge.Start);
                    await Assert.That(form.Knots[^1]).IsEqualTo(edge.End);
                }
                if (index == 4)
                {
                    await Assert.That(form.Knots[0]).IsEqualTo(0d);
                    await Assert.That(form.Knots[^1]).IsEqualTo(4d);
                    await Assert.That(edge.Start).IsGreaterThan(0);
                    await Assert.That(edge.End).IsLessThan(4);
                }

                var body = await RoundTripAsync(edge, analytic.Evaluate(start), analytic.Evaluate(end));
                var curve = body.GetEdge(new(0)).Curve;
                var observations = rust[key + "-jets"];
                for (var sample = 0; sample < observations.Length / 12; sample++)
                {
                    var offset = sample * 12;
                    var angle = observations[offset];
                    var parameter = Math.Clamp(ConicSplineForm.ParameterAtAngle(angle), edge.Start, edge.End);
                    var inverse = ConicSplineForm.AngleAtParameter(parameter);
                    await GeometryAssert.Close(parameter, observations[offset + 1], key + " SolidCore parameter");
                    await GeometryAssert.Close(inverse, observations[offset + 2], key + " SolidCore inverse");
                    await GeometryAssert.Close(inverse, angle, key + " angular inverse");

                    var side = sample == 6 ? SplineKnotSide.Left : SplineKnotSide.Right;
                    var jet = curve.EvaluateJet(parameter, side);
                    await AssertAgainst(jet.Position, observations, offset + 3, key + " SolidCore point");
                    // Differentiation magnifies control rounding by one inverse span width per order.
                    var width = SpanWidth(form.Knots.AsSpan(), parameter, side);
                    const double epsilon = 2.220446049250313e-16;
                    var derivativeTolerance = 2e-12 + 24 * epsilon / width;
                    await AssertVectorClose(jet.FirstDerivative, ReadVector(observations, offset + 6), derivativeTolerance,
                        key + " SolidCore derivative");
                    var expected = analytic.EvaluateJet(angle, side);
                    var point = expected.Position;
                    await AssertAgainst(jet.Position, [point.X, point.Y, point.Z], 0, key + " analytic point");
                    await Assert.That(jet.TryGetFrenetFrame(out var frenet)).IsTrue();
                    await Assert.That(expected.TryGetFrenetFrame(out var analyticFrenet)).IsTrue();
                    var curvatureTolerance = 2e-12 + 8 * epsilon / (width * width);
                    await AssertVectorClose(frenet.CurvatureVector, ReadVector(observations, offset + 9), curvatureTolerance,
                        key + " SolidCore curvature");
                    await AssertVectorClose(frenet.CurvatureVector, analyticFrenet.CurvatureVector, curvatureTolerance, key + " analytic curvature");
                }
            }
        }
    }

    [Test]
    public async Task Should_preserve_the_circle_curvature_in_both_parameterizations()
    {
        var circle = new Circle3d(CreateFrame(), 7);
        var (curve, interval) = ConicSplineForm.Create(circle, .2, 6.2);
        for (var index = 0; index < 200; index++)
        {
            var fraction = (index + .37) / 200;
            await Check(((ICurve3d)circle).EvaluateJet(.2 + 6 * fraction, SplineKnotSide.Right));
            await Check(curve.EvaluateJet(interval.Min + interval.Length * fraction));
        }

        async Task Check(CurveDerivatives3d jet)
        {
            var x = circle.Center.X - jet.Position.X;
            var y = circle.Center.Y - jet.Position.Y;
            var z = circle.Center.Z - jet.Position.Z;
            await GeometryAssert.Close(double.Hypot(double.Hypot(x, y), z), 7, "circle radius");
            await Assert.That(jet.TryGetFrenetFrame(out var frenet)).IsTrue();
            await AssertAgainst(frenet.CurvatureVector, [x / 49, y / 49, z / 49], 0, "analytic curvature");
        }
    }

    [Test]
    public async Task Should_generate_a_line_form_in_its_original_parameter()
    {
        var rust = await ReadRust();
        var label = new SegmentRecord(new(2, -1, 3), new(2, -1, 4));
        var edge = BrepConverter.WithAnalyticEdgeForm(new(label, -.5, 1.5, 0, 1, false, null));
        var form = (SplineCurveRecord)edge.Curve;
        var net = rust["line-net"];
        await Assert.That(form.Degree).IsEqualTo(1);
        await Assert.That(form.Knots).IsEquivalentTo(net.Skip(3).Take((int)net[2]));
        await Assert.That(edge.Start).IsEqualTo(net[0]);
        await Assert.That(edge.End).IsEqualTo(net[1]);
        var body = await RoundTripAsync(edge, new(2, -1, 2.5), new(2, -1, 4.5));
        var curve = body.GetEdge(new(0)).Curve;
        for (var index = 0; index < 7; index++)
        {
            var offset = index * 12;
            var observations = rust["line-jets"];
            var parameter = observations[offset];
            var jet = curve.EvaluateJet(parameter, SplineKnotSide.Right);
            await AssertAgainst(jet.Position, observations, offset + 3, "SolidCore line point");
            await AssertAgainst(jet.FirstDerivative, observations, offset + 6, "SolidCore line derivative");
        }
    }

    [Test]
    public async Task Should_refuse_invalid_intervals_and_keep_the_native_curve_form_rounding()
    {
        var rust = (await ReadRust())["invalid"];
        var circle = new Circle3d(default, 1);
        (double Start, double End)[] cases =
        [
            (0, 0), (1, 0), (0, Math.Tau + 1e-6), (double.NaN, 1), (0, double.PositiveInfinity), (0, Math.Tau + 3e-9),
        ];
        for (var i = 0; i < cases.Length - 1; i++)
        {
            var (start, end) = cases[i];
            await Assert.That(rust[i]).IsEqualTo(0d);
            Action create = () => ConicSplineForm.Create(circle, start, end);
            await Assert.That(create).Throws<ArgumentOutOfRangeException>();
        }
        await Assert.That(rust[^1]).IsEqualTo(1d);
        var (curve, interval) = ConicSplineForm.Create(circle, cases[^1].Start, cases[^1].End);
        await Assert.That(interval.Max).IsGreaterThan(4);
        await Assert.That(curve.DomainEnd).IsEqualTo(interval.Max);

        // A labeled B-rep edge additionally needs SolidCore's tighter conic certificate.
        var label = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 1);
        Action attach = () => BrepConverter.WithAnalyticEdgeForm(new(label, cases[^1].Start, cases[^1].End, 0, 1, false, null));
        await Assert.That(attach).Throws<ArgumentException>();
    }

    private static Frame3d CreateFrame()
    {
        if (!Frame3d.TryCreate(new(Center.X, Center.Y, Center.Z), new(X.X, X.Y, X.Z), new(Y.X, Y.Y, Y.Z), out var frame))
            throw new InvalidOperationException("The test frame must be orthogonal.");
        return frame;
    }

    private static async Task<Brep> RoundTripAsync(EdgeRecord edge, Point3d start, Point3d end)
    {
        var record = new BrepRecord(BrepRecord.CurrentVersion, [new(new(start.X, start.Y, start.Z), null),
            new(new(end.X, end.Y, end.Z), null)], [edge], [], [], [new([], [0])], [new(true, false, [new(0, false)])]);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        return body;
    }

    private static async Task AssertKnotsAndControls(EdgeRecord edge, double[] net)
    {
        var form = (HomogeneousSplineCurveRecord)edge.Curve;
        await GeometryAssert.Close(edge.Start, net[0], "modeled start");
        await GeometryAssert.Close(edge.End, net[1], "modeled end");
        await Assert.That(form.Knots.Length).IsEqualTo((int)net[2]);
        for (var i = 0; i < form.Knots.Length; i++)
            await GeometryAssert.Close(form.Knots[i], net[3 + i], "quarter knot");
        await Assert.That(form.Controls.Length).IsEqualTo((net.Length - 3 - form.Knots.Length) / 4);
        for (var i = 0; i < form.Controls.Length; i++)
        {
            var control = form.Controls[i];
            var offset = 3 + form.Knots.Length + 4 * i;
            await AssertAgainst(new Point3d(control.Numerator.X, control.Numerator.Y, control.Numerator.Z), net, offset, "homogeneous control");
            await GeometryAssert.Close(control.Weight, net[offset + 3], "homogeneous weight");
        }
    }
    private static double SpanWidth(ReadOnlySpan<double> knots, double parameter, SplineKnotSide side)
    {
        for (var i = 3; i < knots.Length; i++)
            if (knots[i - 1] < knots[i] && knots[i - 1] <= parameter &&
                (parameter < knots[i] || (side == SplineKnotSide.Left && parameter == knots[i])))
                return knots[i] - knots[i - 1];
        throw new ArgumentOutOfRangeException(nameof(parameter));
    }

    private static Vector3d ReadVector(double[] values, int offset) => new(values[offset], values[offset + 1], values[offset + 2]);

    private static async Task AssertVectorClose(Vector3d actual, Vector3d expected, double tolerance, string description)
    {
        var error = double.Hypot(double.Hypot(actual.X - expected.X, actual.Y - expected.Y), actual.Z - expected.Z);
        await Assert.That(error).IsLessThanOrEqualTo(tolerance).Because(description);
    }

    private static Task AssertAgainst(Point3d point, double[] values, int offset, string description) =>
        AssertAgainst(new Vector3d(point.X, point.Y, point.Z), values, offset, description);

    private static async Task AssertAgainst(Vector3d vector, double[] values, int offset, string description)
    {
        await GeometryAssert.Close(vector.X, values[offset], description + " X");
        await GeometryAssert.Close(vector.Y, values[offset + 1], description + " Y");
        await GeometryAssert.Close(vector.Z, values[offset + 2], description + " Z");
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("analytic_curve_forms", "TEDTOOLKIT_ANALYTIC_CURVE_FORMS_SOLIDCORE_REFERENCE");
}
