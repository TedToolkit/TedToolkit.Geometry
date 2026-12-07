namespace TedToolkit.Geometry.Tests;

internal sealed class BSplineSpanSpeedTests
{
    /// <summary>Replays the polynomial and rational span samples, including translated controls and sided knots.</summary>
    [Test]
    [Arguments("polynomial")]
    [Arguments("rational")]
    [Arguments("translated-rational")]
    [Arguments("knot-left")]
    [Arguments("knot-right")]
    public async Task Should_match_native_span_speeds_and_derivative_rounding(string name)
    {
        var expected = (await ReadReference())[name];
        var (curve, start, end) = CreateCurve(name);
        var span = curve.GetSpanSpeed(end, SplineKnotSide.Left);
        await Assert.That(span.Interval).IsEqualTo(new ParameterInterval(start, end));
        await Assert.That(span.IsConstant).IsFalse();
        await Assert.That(span.FirstControlPoint).IsEqualTo(new Point3d(expected[2], expected[3], expected[4]));
        await Assert.That(span.RoundingBound).IsEqualTo(expected[1]).Within(expected[1] * 1e-12);

        var cursor = 5;
        foreach (var parameter in new[] { start, double.Lerp(start, end, .375), end })
        {
            await Assert.That(span.Evaluate(parameter)).IsEqualTo(expected[cursor++]).Within(1e-13);
            var offset = span.EvaluateOffset(parameter);
            if (curve.Weights.IsEmpty)
            {
                var side = parameter == end ? SplineKnotSide.Left : SplineKnotSide.Right;
                await Assert.That(offset.Subtract(curve.Evaluate(parameter, side).OffsetFrom(span.FirstControlPoint)).Length)
                    .IsLessThanOrEqualTo(1e-13);
            }
            else
            {
                await Assert.That(offset.X).IsEqualTo(expected[cursor++]).Within(1e-13);
                await Assert.That(offset.Y).IsEqualTo(expected[cursor++]).Within(1e-13);
                await Assert.That(offset.Z).IsEqualTo(expected[cursor++]).Within(1e-13);
            }
        }
    }

    /// <summary>Checks exact stationary rational spans and parameter ownership at an interior knot.</summary>
    [Test]
    public async Task Should_return_zero_for_coincident_controls_and_keep_each_side_of_a_knot()
    {
        var expected = (await ReadReference())["constant-rational"];
        var first = new Point3d(4, -2, 1);
        var curve = new BSplineCurve(2, [first, first, first], [0, 0, 0, 1, 1, 1], [1, 2, 4]);
        var span = curve.GetSpanSpeed(.5);
        await Assert.That(span.IsConstant && expected[0] == 1).IsTrue();
        await Assert.That(span.RoundingBound).IsEqualTo(expected[1]);
        await Assert.That(span.Evaluate(.75)).IsEqualTo(0);
        await Assert.That(span.EvaluateOffset(.75)).IsEqualTo(default(Vector3d));

        var (corner, _, _) = CreateCurve("knot-left");
        var left = corner.GetSpanSpeed(.5, SplineKnotSide.Left);
        var right = corner.GetSpanSpeed(.5);
        await Assert.That(left.Evaluate(.5)).IsEqualTo(2);
        await Assert.That(right.Evaluate(.5)).IsEqualTo(6);
        await Assert.That(() => left.Evaluate(Math.BitIncrement(.5))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => right.EvaluateOffset(Math.BitDecrement(.5))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => curve.GetSpanSpeed(double.NaN)).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Checks the common weight scale and the connection to rounded scalar quadrature.</summary>
    [Test]
    public async Task Should_integrate_a_translated_span_with_its_own_rounding_bound()
    {
        var (curve, _, _) = CreateCurve("rational");
        var (shifted, _, _) = CreateCurve("translated-rational");
        var heavyWeights = new[] { Math.ScaleB(1, 900), Math.ScaleB(.75, 900), Math.ScaleB(1.5, 900) };
        var heavy = new BSplineCurve(curve.Degree, curve.ControlPoints, curve.Knots, heavyWeights);
        var speed = curve.GetSpanSpeed(.5);
        var shiftSpeed = shifted.GetSpanSpeed(.5);
        var heavySpeed = heavy.GetSpanSpeed(.5);
        await Assert.That(shiftSpeed.RoundingBound).IsEqualTo(speed.RoundingBound);
        await Assert.That(heavySpeed.RoundingBound).IsEqualTo(speed.RoundingBound);
        await Assert.That(heavySpeed.Evaluate(.25)).IsEqualTo(speed.Evaluate(.25));

        var length = OdeIntegrator.IntegrateScalar(0, 1, 5e-10, shiftSpeed.Evaluate, shiftSpeed.RoundingBound, 4);
        await Assert.That(length).IsEqualTo(curve.GetArcLength(relativeTolerance: 1e-12)).Within(2e-9);
    }

    private static (BSplineCurve Curve, double Start, double End) CreateCurve(string name)
    {
        if (name is "knot-left" or "knot-right")
        {
            var corner = new BSplineCurve(1, [new(0, 0, 0), new(1, 0, 0), new(1, 3, 0)], [0, 0, .5, 1, 1]);
            return name == "knot-left" ? (corner, 0, .5) : (corner, .5, 1);
        }

        var shift = name == "translated-rational" ? Math.ScaleB(1, 40) : 0;
        Point3d[] controls = [new(shift, -shift, shift), new(shift + 2, 1 - shift, shift + 2), new(shift + 4, -shift, shift + 4)];
        double[] weights = name == "polynomial" ? [] : [1, .75, 1.5];
        return (new BSplineCurve(2, controls, [0, 0, 0, 1, 1, 1], weights), 0, 1);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("span_speed", "TEDTOOLKIT_SPAN_SPEED_REFERENCE");
}
