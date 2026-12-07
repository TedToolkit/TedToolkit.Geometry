using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormGuideCurveTests
{
    private static readonly Coordinate3 Origin = new(1, 2, 3);
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly Coordinate3 Z = new(0, 0, 1);
    private static readonly SegmentRecord Line = new(Origin, new(2, 2, 5));
    private static readonly CircleRecord Circle = new(Origin, Y, Z, 3);
    private static readonly EllipseRecord Ellipse = new(Origin, Y, Z, 3, 1.5);
    private static readonly PolylineRecord Polyline = new([default, X, new(1, 2, 0), new(1, 2, 3)]);
    private static readonly ImmutableArray<HomogeneousCoordinate3> Controls =
        [new(default, 1), new(new(.5, 1, 0), .5), new(new(5, 2, .5), 2),
            new(new(3, -.25, .5), 1.5), new(new(6, 2, 2), 2), new(new(4, 1, 2), 1)];
    private static readonly HomogeneousSplineCurveRecord Cubic = new(3, Controls, [0, 0, 0, 0, .3, .7, 1, 1, 1, 1]);
    private static readonly HomogeneousSplineCurveRecord Broken = new(2, Controls, [0, 0, 0, .5, .5, .5, 1, 1, 1]);

    [Test]
    [Arguments("line-guide")]
    [Arguments("circle-guide")]
    [Arguments("ellipse-guide")]
    [Arguments("polyline-guide")]
    [Arguments("rational-guide")]
    [Arguments("broken-guide")]
    public async Task Should_match_native_exact_guide_controls_and_verify_interior_evaluation(string name)
    {
        var native = await FormControlTransformTests.ReadNative();
        (CurveRecord Source, TrimIntervalRecord Interval) input = name switch
        {
            "line-guide" => (Line, new(-1, 2)),
            "circle-guide" => (Circle, new(.2, 1.7)),
            "ellipse-guide" => (Ellipse, new(.2, .2 + Math.Tau)),
            "polyline-guide" => (Polyline, new(.25, 2.75)),
            "rational-guide" => (Cubic, new(.15, .9)),
            _ => (Broken, new(0, 1)),
        };
        var portable = JsonSerializer.Deserialize<CurveRecord>(JsonSerializer.Serialize(input.Source))!;
        var budget = 4096;
        var success = FormEditingOperations.TryExtractGuide(portable, input.Interval, ref budget, out var pieces);
        await Assert.That(success).IsTrue();
        await SplineSpaceTests.Match([1, budget, pieces.Length, .. pieces.SelectMany(piece =>
            new double[] { piece.Controls.Length }.Concat(piece.Controls.SelectMany(Values)))], native[name], name);

        var source = CurveConverter.ToKernel(portable);
        var isConic = source is Circle3d or Ellipse3d;
        var measuredMax = 0d;
        foreach (var piece in pieces)
        {
            var degree = piece.Controls.Length - 1;
            var knots = new double[2 * piece.Controls.Length];
            knots.AsSpan(piece.Controls.Length).Fill(1);
            var bezier = new HomogeneousBSplineCurve(degree, piece.Controls.Select(Read).ToArray(), knots);
            for (var index = 0; index <= 8; index++)
            {
                var t = index / 8d;
                var parameter = double.Lerp(piece.Interval.Start, piece.Interval.End, t);
                var sourceParameter = isConic ? ConicSplineForm.AngleAtParameter(parameter) : parameter;
                var side = index == 8 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var actual = source is LineSegment3d line ? line.Evaluate(sourceParameter) : source.Evaluate(sourceParameter, side);
                measuredMax = Math.Max(measuredMax, bezier.Evaluate(t).OffsetFrom(actual).Length);
            }
        }
        await Assert.That(measuredMax).IsLessThan(1e-11);
    }

    [Test]
    [Arguments("circle-budget", 32)]
    [Arguments("rational-budget", 69)]
    [Arguments("outside-domain", 4096)]
    [Arguments("tiny-weight", 4096)]
    [Arguments("procedural-guide", 4096)]
    public async Task Should_match_native_budget_accounting_on_refusals(string name, int budget)
    {
        var native = await FormControlTransformTests.ReadNative();
        var plane = new PlaneSurfaceRecord(default, X, Y);
        (CurveRecord Source, TrimIntervalRecord Interval) input = name switch
        {
            "circle-budget" => (Circle, new(.2, 1.7)),
            "rational-budget" => (Cubic, new(.15, .9)),
            "outside-domain" => (Polyline, new(-.25, 2.75)),
            "tiny-weight" => (new HomogeneousSplineCurveRecord(1, [new(default, 2.2250738585072014e-308), new(X, 1)], [0, 0, 1, 1]), new(0, 1)),
            _ => (new SurfaceIntersectionCurveRecord(plane, plane, Line, 1e-6), new(0, 1)),
        };
        var success = FormEditingOperations.TryExtractGuide(input.Source, input.Interval, ref budget, out var spans);
        await SplineSpaceTests.Match([success ? 1 : 0, budget], native[name], name);
        await Assert.That(spans.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_match_native_separate_spans_at_a_break_and_charge_span_copies()
    {
        var native = await FormControlTransformTests.ReadNative();
        var controls = Controls.Select(Read).ToArray();
        var remaining = 4096;
        await Assert.That(FormGuideCurves3d.TryReadBezierSpans(2, Broken.Knots.AsSpan(), controls, ref remaining, out var spans)).IsTrue();
        await SplineSpaceTests.Match([remaining, spans.Length, .. spans.SelectMany(span => new[] { span.Interval.Min, span.Interval.Max })],
            native["split-guide-intervals"], "broken source intervals");
        await Assert.That(spans[0].Controls[^1]).IsEqualTo(controls[2]);
        await Assert.That(spans[1].Controls[0]).IsEqualTo(controls[3]);
        var limited = 17;
        var refused = !FormGuideCurves3d.TryReadBezierSpans(2, Broken.Knots.AsSpan(), controls, ref limited, out var partial);
        await SplineSpaceTests.Match([refused ? 1 : 0, limited], native["split-guide-budget"], "span copy budget");
        await Assert.That(partial.IsEmpty).IsTrue();
    }

    private static HomogeneousPoint3d Read(HomogeneousCoordinate3 p) => new(new(p.Numerator.X, p.Numerator.Y, p.Numerator.Z), p.Weight);
    private static double[] Values(HomogeneousCoordinate3 p) => [p.Numerator.X, p.Numerator.Y, p.Numerator.Z, p.Weight];
}
