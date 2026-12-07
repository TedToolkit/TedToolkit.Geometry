namespace TedToolkit.Geometry.Tests;

internal sealed class CubicBezierSpansTests
{
    /// <summary>Matches the native Hermite control net on its authored domain.</summary>
    [Test]
    public async Task Should_interpolate_the_endpoint_jets_of_a_hermite_curve()
    {
        var source = new HermiteCurve3d(default, new(3, 3, 0), new(4, 0, 0), new(3, -3, 0));
        var spans = source.CreateCubicBezierSpans([0, 1]);
        await BezierSpanReference.Check(spans, (await BezierSpanReference.Read())["hermite"]);
        for (var i = 0; i <= 8; i++)
            await Assert.That(source.Evaluate(i / 8d).OffsetFrom(spans[0].Evaluate(i / 8d)).Length).IsLessThan(1e-12);
    }

    /// <summary>Matches pinned cubic approximation controls and re-reads a higher-degree source at the split.</summary>
    [Test]
    public async Task Should_refit_the_midpoint_to_the_original_curve_and_preserve_outer_endpoint_jets()
    {
        var source = new BSplineCurve(4, [default, new(0, 2, 1), new(2, 7, -1), new(4, -3, 2), new(8, 1, 0)],
            [2, 2, 2, 2, 2, 5, 5, 5, 5, 5]);
        var native = await BezierSpanReference.Read();
        var spans = source.CreateCubicBezierSpans([2, 3.2, 5]);
        await BezierSpanReference.Check(spans, native["quartic-fit"]);

        var (left, right) = source.RefineCubicBezierSpan(spans[0]);

        await BezierSpanReference.Check([left, right], native["quartic-split"]);
        var joint = left.DomainEnd;
        await Assert.That(spans[0].Evaluate(joint).OffsetFrom(source.Evaluate(joint)).Length).IsGreaterThan(1e-4);
        await CheckJet(left, joint, SplineKnotSide.Left);
        await CheckJet(right, joint, SplineKnotSide.Right);
        await CheckJet(left, left.DomainStart, SplineKnotSide.Right);
        await CheckJet(right, right.DomainEnd, SplineKnotSide.Left);

        async Task CheckJet(BSplineCurve fitted, double parameter, SplineKnotSide side)
        {
            var actual = fitted.EvaluateJet(parameter, side);
            var expected = source.EvaluateJet(parameter, side);
            await Assert.That(actual.Position.OffsetFrom(expected.Position).Length).IsLessThan(1e-12);
            await Assert.That(actual.FirstDerivative.Subtract(expected.FirstDerivative).Length).IsLessThan(1e-10);
        }
    }

    /// <summary>Preserves the endpoint derivatives when rounding makes the two parameter widths different.</summary>
    [Test]
    public async Task Should_preserve_derivatives_at_a_rounded_midpoint()
    {
        const double start = 1;
        var end = double.BitIncrement(double.BitIncrement(double.BitIncrement(start)));
        var source = new BSplineCurve(3, [default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0)],
            [start, start, start, start, end, end, end, end]);

        var (left, right) = source.RefineCubicBezierSpan(source);

        var expected = source.EvaluateJet(start).FirstDerivative.X;
        await Assert.That(left.DomainEnd - start).IsNotEqualTo(end - right.DomainStart);
        await Assert.That(left.EvaluateJet(start).FirstDerivative.X / expected).IsEqualTo(1).Within(1e-14);
        await Assert.That(right.EvaluateJet(end).FirstDerivative.X / expected).IsEqualTo(1).Within(1e-14);
    }

    /// <summary>Rejects invalid stations and a noncubic refinement input.</summary>
    [Test]
    public async Task Should_reject_invalid_sampling_inputs()
    {
        var segment = new LineSegment3d(default, new(1, 0, 0));
        Func<BSplineCurve[]> repeated = () => segment.CreateCubicBezierSpans([0, .5, .5, 1]);
        Func<(BSplineCurve, BSplineCurve)> linear = () => segment.RefineCubicBezierSpan(segment.ToBSplineCurve());
        await Assert.That(repeated).Throws<ArgumentOutOfRangeException>();
        await Assert.That(linear).Throws<ArgumentException>();
    }
}

internal static class BezierSpanReference
{
    internal static Task<IReadOnlyDictionary<string, double[]>> Read() =>
        SolidCoreReference.ReadObservations("bezier_curve_spans", "TEDTOOLKIT_BEZIER_CURVE_SPANS_REFERENCE");

    internal static async Task Check(BSplineCurve[] spans, double[] expected)
    {
        await Assert.That(spans.Length).IsEqualTo((int)expected[0]);
        var offset = 1;
        foreach (var span in spans)
        {
            await Assert.That(span.Degree).IsEqualTo((int)expected[offset++]);
            await Assert.That(span.DomainStart).IsEqualTo(expected[offset++]).Within(1e-14);
            await Assert.That(span.DomainEnd).IsEqualTo(expected[offset++]).Within(1e-14);
            for (var i = 0; i <= span.Degree; i++)
            {
                var point = span.ControlPoints[i];
                var weight = span.Weights.IsEmpty ? 1d : span.Weights[i];
                await Assert.That(point.OffsetFrom(new(expected[offset], expected[offset + 1], expected[offset + 2])).Length)
                    .IsLessThan(1e-12);
                await Assert.That(weight).IsEqualTo(expected[offset + 3]).Within(1e-14);
                offset += 4;
            }
        }
        await Assert.That(offset).IsEqualTo(expected.Length);
    }
}
