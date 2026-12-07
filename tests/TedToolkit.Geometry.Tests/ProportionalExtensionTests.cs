using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ProportionalExtensionTests
{
    [Test]
    [Arguments("line", 5d, CurveEnd.End)]
    [Arguments("straight", 3d, CurveEnd.End)]
    [Arguments("cubic-end", 3d, CurveEnd.End)]
    [Arguments("cubic-start", 2d, CurveEnd.Start)]
    [Arguments("hook-small", .5, CurveEnd.End)]
    [Arguments("hook-large", 3d, CurveEnd.End)]
    [Arguments("arc-start", 1d, CurveEnd.Start)]
    [Arguments("arc-end", 1d, CurveEnd.End)]
    public async Task Should_match_pinned_control_positions_and_certify_requested_arc_length(string key, double distance, CurveEnd end)
    {
        var source = Source(key);
        var native = (await LoftCircleMatchingTests.ReadNative())[$"proportion-{key}"];
        var success = source.TryExtendKeepingProportion(distance, end, out var extended, out var lengthBounds);
        await Assert.That(success).IsTrue().Because(key);
        var result = extended!;
        await Assert.That(result.Degree).IsEqualTo(source.Degree);
        await Assert.That(result.ControlPoints.Length).IsEqualTo(source.ControlPoints.Length);
        await Assert.That(result.Knots.SequenceEqual(source.Knots)).IsTrue();
        await Assert.That(result.Weights.SequenceEqual(source.Weights)).IsTrue();
        var fixedIndex = end == CurveEnd.Start ? source.ControlPoints.Length - 1 : 0;
        await Assert.That(result.ControlPoints[fixedIndex]).IsEqualTo(source.ControlPoints[fixedIndex]);

        var originalLength = source.GetArcLength(relativeTolerance: 1e-10);
        var measuredLength = result.GetArcLength(relativeTolerance: 1e-10);
        var width = distance * 1e-7;
        await Assert.That(measuredLength - originalLength).IsEqualTo(distance).Within(width);
        await Assert.That(lengthBounds.Lower).IsLessThanOrEqualTo(measuredLength + 1e-10);
        await Assert.That(lengthBounds.Upper).IsGreaterThanOrEqualTo(measuredLength - 1e-10);
        await Assert.That(lengthBounds.Upper - lengthBounds.Lower).IsLessThanOrEqualTo(width * .25);
        await Assert.That(measuredLength).IsEqualTo(native[0]).Within(width * 2);
        for (var i = 0; i < result.ControlPoints.Length; i++)
        {
            var pinned = new Point3d(native[1 + 3 * i], native[2 + 3 * i], native[3 + 3 * i]);
            await Assert.That(result.ControlPoints[i].OffsetFrom(pinned).Length).IsLessThan(width * 2);
        }
    }

    [Test]
    public async Task Should_match_pinned_refusals_and_leave_the_source_on_failed_growth()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["proportion-refusals"];
        await Assert.That(native.SequenceEqual(new double[] { 1, 1, 1, 1 })).IsTrue();
        await Assert.That(() => Source("line").TryExtendKeepingProportion(0, CurveEnd.End, out _, out _)).Throws<ArgumentOutOfRangeException>();
        var point = Polynomial(new(1, 1, 1), new(1, 1, 1));
        await Assert.That(() => point.TryExtendKeepingProportion(1, CurveEnd.End, out _, out _)).Throws<InvalidOperationException>();
        var longCurve = Polynomial(default, new(200, 300, 0), new(600, 300, 100), new(900, 0, 0));
        var controls = longCurve.ControlPoints.ToArray();
        foreach (var end in new[] { CurveEnd.Start, CurveEnd.End })
        {
            await Assert.That(longCurve.TryExtendKeepingProportion(1e-6, end, out var result, out var bounds)).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(bounds).IsEqualTo(default(CurveLengthBounds));
        }
        await Assert.That(longCurve.ControlPoints.SequenceEqual(controls)).IsTrue();
        await Assert.That(() => longCurve.TryExtendKeepingProportion(1, CurveEnd.End, out _, out _, new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments("natural", CurveExtensionStyle.Natural)]
    [Arguments("linear", CurveExtensionStyle.Linear)]
    [Arguments("proportion", CurveExtensionStyle.Proportion)]
    public async Task Should_match_both_ends_through_curve_records(string key, CurveExtensionStyle style)
    {
        var source = (SplineCurveRecord)CurveConverter.ToRecord(Source("line"));
        var native = (await LoftCircleMatchingTests.ReadNative())[$"extension-{key}"];
        var success = CurveOperations.TryExtend(source, 2, CurveExtensionEnds.Both, style, out var extended);
        await Assert.That(success).IsTrue();
        var result = (BSplineCurve)CurveConverter.ToKernel(extended!);
        await Assert.That(result.Evaluate(result.DomainStart).X).IsEqualTo(native[0]).Within(1e-8);
        await Assert.That(result.Evaluate(result.DomainEnd).X).IsEqualTo(native[1]).Within(1e-8);
        if (style == CurveExtensionStyle.Proportion)
            await Assert.That(result.Knots.SequenceEqual(source.Knots.AsSpan())).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_rational_record_weights_and_reject_a_closed_input()
    {
        var source = Source("arc-start");
        var record = CurveConverter.ToRecord(source);
        await Assert.That(CurveOperations.TryExtend(record, 1, CurveExtensionEnds.Both, CurveExtensionStyle.Proportion,
            out var extended)).IsTrue();
        var result = (BSplineCurve)CurveConverter.ToKernel(extended!);
        await Assert.That(result.Weights.SequenceEqual(source.Weights)).IsTrue();
        await Assert.That(result.GetArcLength() - source.GetArcLength()).IsEqualTo(2).Within(2e-7);
        var closed = CurveConverter.ToRecord(Polynomial(default, new(2, 1, 0), default));
        await Assert.That(() => CurveOperations.TryExtend(closed, 1, CurveExtensionEnds.Start, CurveExtensionStyle.Proportion,
            out _)).Throws<ArgumentException>();
    }

    private static BSplineCurve Source(string key) => key switch
    {
        "line" => Polynomial(default, new(10, 0, 0)),
        "straight" => Polynomial(default, new(1, 0, 0), new(3, 0, 0), new(6, 0, 0)),
        "cubic-end" or "cubic-start" => Polynomial(default, new(2, 3, 0), new(6, 3, 0), new(9, 0, 0)),
        "hook-small" or "hook-large" => Polynomial(default, new(10, 0, 0), new(10, .1, 0), new(9, .1, 0)),
        _ => new(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]),
    };

    private static BSplineCurve Polynomial(params Point3d[] controls)
    {
        var knots = new double[2 * controls.Length];
        knots.AsSpan(controls.Length).Fill(1);
        return new(controls.Length - 1, controls, knots);
    }
}
