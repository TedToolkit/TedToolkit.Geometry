using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SweepRecordCurveTests
{
    private static readonly double[] Fractions = [0, .125, .375, .625, .875, 1];

    [Test]
    [Arguments("line")]
    [Arguments("line-zero")]
    [Arguments("invalid-interval")]
    [Arguments("reversed-interval")]
    [Arguments("nonfinite-interval")]
    [Arguments("polyline-partial")]
    [Arguments("polyline-full")]
    [Arguments("polyline-joint")]
    [Arguments("polyline-left")]
    [Arguments("polyline-right")]
    [Arguments("polyline-repeated")]
    [Arguments("circle-arc")]
    [Arguments("circle-full")]
    [Arguments("circle-long")]
    [Arguments("circle-skew")]
    [Arguments("spline-full")]
    [Arguments("spline-cut")]
    [Arguments("spline-cover")]
    [Arguments("spline-outside")]
    [Arguments("spline-snap")]
    [Arguments("spline-unclamped")]
    [Arguments("spline-unclamped-full")]
    [Arguments("spline-rational")]
    [Arguments("spline-signed")]
    [Arguments("ellipse-cut")]
    [Arguments("ellipse-full")]
    [Arguments("ellipse-long")]
    [Arguments("ellipse-seam")]
    [Arguments("ellipse-negative")]
    [Arguments("ellipse-skew")]
    [Arguments("ellipse-two-turns")]
    [Arguments("ellipse-narrow")]
    [Arguments("ellipse-near-full")]
    [Arguments("ellipse-small-excess")]
    [Arguments("intersection")]
    public async Task Should_match_exact_sweep_curves_from_record_geometry(string name)
    {
        var (record, start, end) = ReadCase(name);
        var row = (await CurvatureSampleReference.Read())[$"sweep-record-{name}"];
        ICurve3d[] result;
        try
        {
            result = CurveOperations.CreateSweepCurves(record, start, end);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException && row[0] != 1)
        {
            return;
        }
        await Assert.That(row[0]).IsEqualTo(1d);
        await Assert.That(result.Length).IsEqualTo((int)row[1]);
        var offset = 2;
        for (var i = 0; i < result.Length; i++)
        {
            var piece = result[i];
            var (kind, degree) = piece switch
            {
                LineSegment3d => (0, 1),
                CircularArc3d => (1, 2),
                BSplineCurve spline => (2, spline.Degree),
                HomogeneousBSplineCurve spline => (2, spline.Degree),
                _ => throw new InvalidOperationException("Unexpected sweep curve type."),
            };
            await Assert.That(kind).IsEqualTo((int)row[offset++]);
            await Assert.That(degree).IsEqualTo((int)row[offset++]);
            var parameterScale = record is EllipseRecord ? Math.PI / 180 : 1;
            await Assert.That(piece.DomainStart).IsEqualTo(row[offset++] * parameterScale).Within(2e-13);
            await Assert.That(piece.DomainEnd).IsEqualTo(row[offset++] * parameterScale).Within(2e-13);
            foreach (var fraction in Fractions)
            {
                var parameter = double.Lerp(piece.DomainStart, piece.DomainEnd, fraction);
                var point = piece.Evaluate(parameter);
                var native = new Point3d(row[offset], row[offset + 1], row[offset + 2]);
                offset += 3;
                // A narrow interval of a full ellipse loses relative parameter precision in either representation.
                await Assert.That(point.OffsetFrom(native).Length).IsLessThan(name == "ellipse-narrow" ? 2e-6 : 2e-10);
            }
            if (i > 0)
                await Assert.That(piece.Evaluate(piece.DomainStart)).IsEqualTo(result[i - 1].Evaluate(result[i - 1].DomainEnd));
        }
        await Assert.That(offset).IsEqualTo(row.Length);
    }

    [Test]
    public async Task Should_preserve_rational_derivatives_and_refuse_zero_weights()
    {
        var (record, start, end) = ReadCase("spline-rational");
        var spline = (HomogeneousBSplineCurve)CurveOperations.CreateSweepCurves(record, start, end)[0];
        var source = CurveConverter.ToKernel(record);
        foreach (var parameter in new[] { start, .3, .7, end })
        {
            var jet = spline.EvaluateJet(parameter, SplineKnotSide.Right);
            var expected = source.EvaluateJet(parameter, SplineKnotSide.Right);
            await Assert.That(jet.Position.OffsetFrom(expected.Position).Length).IsLessThan(2e-13);
            await Assert.That(jet.FirstDerivative.Subtract(expected.FirstDerivative).Length).IsLessThan(2e-12);
        }
        var original = (HomogeneousSplineCurveRecord)record;
        var bad = original with { Controls = original.Controls.SetItem(1, new(original.Controls[1].Numerator, 0)) };
        Action zeroWeight = () => CurveOperations.CreateSweepCurves(bad, start, end);
        await Assert.That(zeroWeight).Throws<ArgumentException>();
    }

    private static (CurveRecord Record, double Start, double End) ReadCase(string name)
    {
        var line = new SegmentRecord(new(1, 2, 3), new(4, 6, 3));
        var poly = new PolylineRecord([default, new(5, 0, 0), new(5, 5, 0), new(0, 5, 2)]);
        var spline = new SplineCurveRecord(2, [default, new(2, 3, 0), new(5, -1, 1), new(8, 2, 0)], [0, 0, 0, .5, 1, 1, 1], []);
        var unclamped = spline with { Knots = [-1, -.5, 0, .5, 1, 1.5, 2] };
        var weight = Math.Sqrt(.5);
        var rational = new HomogeneousSplineCurveRecord(2, [new(new(10, 0, 0), 1), new(new(10 * weight, 10 * weight, 0), weight),
            new(new(0, 10, 0), 1)], [0, 0, 0, 1, 1, 1]);
        var circle = new CircleRecord(new(1, 2, 3), new(0, 1, 0), new(0, 0, 1), 4);
        var ellipse = new EllipseRecord(default, new(1, 0, 0), new(0, 1, 0), 6, 3);
        var tilted = new EllipseRecord(circle.Center, circle.XAxis, circle.YAxis, 6, 3);
        return name switch
        {
            "line" => (line, -1, 2),
            "line-zero" => (line with { End = line.Start }, -1, 2),
            "invalid-interval" => (line, 1, 1),
            "reversed-interval" => (line, 2, 1),
            "nonfinite-interval" => (line, 0, double.NaN),
            "polyline-partial" => (poly, .5, 2.25),
            "polyline-full" => (poly, 0, 3),
            "polyline-joint" => (poly, 1, 2),
            "polyline-left" => (poly, -.5, 1),
            "polyline-right" => (poly, 2, 3.5),
            "polyline-repeated" => (new PolylineRecord([default, default, new(2, 0, 1)]), 0, 2),
            "circle-arc" => (circle, .5, 2.5),
            "circle-full" => (circle, 0, Math.Tau),
            "circle-long" => (circle, 0, 7),
            "circle-skew" => (new CircleRecord(default, new(1, 0, 0), new(5e-10, 1, 0), 1e6), 0, 2),
            "spline-full" => (spline, 0, 1),
            "spline-cut" => (spline, .2, .7),
            "spline-cover" => (spline, -.1, 1.1),
            "spline-outside" => (spline, -.1, .8),
            "spline-snap" => (spline, -2e-12, .5 + 5e-12),
            "spline-unclamped" => (unclamped, .1, .9),
            "spline-unclamped-full" => (unclamped, 0, 1),
            "spline-rational" => (rational, .1, .9),
            "spline-signed" => (rational with { Controls = rational.Controls.SetItem(1, new(new(10, 10, 0), -.1)) }, .1, .9),
            "ellipse-cut" => (ellipse, .3, 2),
            "ellipse-full" => (ellipse, .3, .3 + Math.Tau),
            "ellipse-long" => (ellipse, 0, Math.Tau + .01),
            "ellipse-seam" => (tilted, 5.8, 7.3),
            "ellipse-negative" => (tilted, -7.3, -5.8),
            "ellipse-skew" => (ellipse with { YAxis = new(5e-10, 1, 0) }, .3, 2),
            "ellipse-two-turns" => (ellipse, .3, .3 + 2 * Math.Tau),
            "ellipse-narrow" => (ellipse, .3, .3 + 5e-9),
            "ellipse-near-full" => (ellipse, .3, .3 + Math.Tau - 1e-5),
            "ellipse-small-excess" => (ellipse, .3, .3 + Math.Tau + 1e-4),
            "intersection" => (new SurfaceIntersectionCurveRecord(new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)),
                new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 0, 1)), line, 1e-6), 0, 1),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }
}
