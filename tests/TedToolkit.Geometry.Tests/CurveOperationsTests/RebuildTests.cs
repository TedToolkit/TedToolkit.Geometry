using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class RebuildTests
{
    /// <summary>Checks the uniform fit, retained endpoints, and deviation bound on the normalized domain.</summary>
    [Test]
    [Arguments("same", 3, 3)]
    [Arguments("compact", 3, 1)]
    [Arguments("linear", 1, 5)]
    [Arguments("constant", 2, 3)]
    public async Task Should_match_the_native_uniform_rebuild(string name, int degree, int spans)
    {
        var source = name == "constant" ? RebuildCurveReference.Wave with
        {
            Controls = [.. Enumerable.Repeat(new Coordinate3(3, 4, -2), 6)],
        } : RebuildCurveReference.Wave;
        var (curve, bound) = CurveOperations.Rebuild(source, degree, spans);
        var native = (await RebuildCurveReference.Read())[$"rebuild-{name}"];
        await Assert.That(native[0]).IsEqualTo(0);
        await Assert.That(bound).IsEqualTo(native[1]).Within(2e-13);
        await Assert.That(curve.Degree).IsEqualTo(degree);
        await EditPointFitReference.CheckRecord(curve, native[2..]);
        var original = (BSplineCurve)CurveConverter.ToKernel(source);
        var result = CurveConverter.ToKernel(curve);
        var unit = original.Reparameterize(new(0, 1));
        await Assert.That(result.DomainStart).IsEqualTo(0d);
        await Assert.That(result.DomainEnd).IsEqualTo(1d);
        await Assert.That(result.Evaluate(0)).IsEqualTo(unit.Evaluate(0));
        await Assert.That(result.Evaluate(1)).IsEqualTo(unit.Evaluate(1));
        for (var i = 0; i <= 80; i++)
        {
            var t = i / 80d;
            await Assert.That(result.Evaluate(t).OffsetFrom(unit.Evaluate(t)).Length).IsLessThanOrEqualTo(bound);
        }
    }

    /// <summary>Checks degree, span budgets, clamping, and rationality requirements.</summary>
    [Test]
    public async Task Should_refuse_the_native_invalid_inputs()
    {
        await Assert.That((await RebuildCurveReference.Read())["rebuild-invalid"].All(value => value == 1)).IsTrue();
        var curve = RebuildCurveReference.Wave;
        var closed = CurveOperations.CreateClosedControlPointSpline(curve.Controls.AsSpan(), 3);
        Action lowDegree = () => CurveOperations.Rebuild(curve, 0, 1);
        Action lowCount = () => CurveOperations.Rebuild(curve, 1, 1);
        Action highCount = () => CurveOperations.Rebuild(curve, 3, 4094);
        Action zeroSpans = () => CurveOperations.Rebuild(curve, 3, 0);
        Action periodic = () => CurveOperations.Rebuild(closed, 3, 3);
        Action weighted = () => CurveOperations.Rebuild(RebuildCurveReference.Arc(), 3, 1);
        await Assert.That(lowDegree).Throws<ArgumentOutOfRangeException>();
        await Assert.That(lowCount).Throws<ArgumentOutOfRangeException>();
        await Assert.That(highCount).Throws<ArgumentOutOfRangeException>();
        await Assert.That(zeroSpans).Throws<ArgumentOutOfRangeException>();
        await Assert.That(periodic).Throws<ArgumentException>();
        await Assert.That(weighted).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_normalize_a_tolerance_rebuild_after_certifying_it_in_the_original_chart()
    {
        var record = RebuildCurveReference.Wave;
        var original = (BSplineCurve)CurveConverter.ToKernel(record);
        var start = original.EvaluateJet(original.DomainStart).FirstDerivative;
        var end = original.EvaluateJet(original.DomainEnd, SplineKnotSide.Left).FirstDerivative;
        var result = CurveOperations.RebuildWithin(record, 3, .002, start, end);

        await Assert.That(result.Status).IsEqualTo(SplineEditStatus.Success);
        await Assert.That(result.DeviationBound.GetValueOrDefault()).IsLessThanOrEqualTo(.002);
        await Assert.That(result.Curve).IsNotNull();
        var fit = (BSplineCurve)CurveConverter.ToKernel(result.Curve!);
        await Assert.That(fit.DomainStart).IsEqualTo(0d);
        await Assert.That(fit.DomainEnd).IsEqualTo(1d);
        var fitStart = fit.EvaluateJet(0).FirstDerivative;
        var fitEnd = fit.EvaluateJet(1, SplineKnotSide.Left).FirstDerivative;
        await Assert.That(fitStart.Cross(start).Length / (fitStart.Length * start.Length)).IsLessThan(1e-7);
        await Assert.That(fitEnd.Cross(end).Length / (fitEnd.Length * end.Length)).IsLessThan(1e-7);
        await Assert.That(fit.Evaluate(0)).IsEqualTo(original.Evaluate(original.DomainStart));
        await Assert.That(fit.Evaluate(1)).IsEqualTo(original.Evaluate(original.DomainEnd));
        for (var i = 0; i <= 32; i++)
        {
            var t = i / 32d;
            var point = original.Evaluate(double.Lerp(original.DomainStart, original.DomainEnd, t));
            await Assert.That(fit.Evaluate(t).OffsetFrom(point).Length).IsLessThanOrEqualTo(result.DeviationBound.GetValueOrDefault());
        }
    }

    [Test]
    public async Task Should_return_refusal_with_the_bound_when_tolerance_or_the_stored_end_direction_cannot_be_met()
    {
        var tooTight = CurveOperations.RebuildWithin(RebuildCurveReference.Wave, 3, double.Epsilon);
        const double offset = 1e9;
        var shortPath = new SplineCurveRecord(3,
            [new(offset, offset, 0), new(offset + 2e-7, offset, 0), new(offset + 5e-7, offset, 0), new(offset + 7.5e-7, offset, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1], []);
        var shortLeg = CurveOperations.RebuildWithin(shortPath, 3, 1e-4, startDirection: new(1, .2, 0));

        await Assert.That(tooTight.Status).IsEqualTo(SplineEditStatus.PastTolerance);
        await Assert.That(tooTight.Curve).IsNull();
        await Assert.That(tooTight.DeviationBound.GetValueOrDefault()).IsGreaterThan(double.Epsilon);
        await Assert.That(shortLeg.Status).IsEqualTo(SplineEditStatus.NoEffect);
        await Assert.That(shortLeg.Curve).IsNull();
        await Assert.That(shortLeg.DeviationBound.GetValueOrDefault()).IsLessThanOrEqualTo(1e-4);
        await Assert.That(() => CurveOperations.RebuildWithin(RebuildCurveReference.Arc(), 3, 1e-4)).Throws<ArgumentException>();
    }
}

internal static class RebuildCurveReference
{
    internal static SplineCurveRecord Wave { get; } = new(3,
        [default, new(1, 2, 0), new(2, -1, 0), new(3, 3, 0), new(4, 0, 1), new(5, 1, 0)],
        [2, 2, 2, 2, 4, 6, 8, 8, 8, 8], []);

    internal static SplineCurveRecord Arc() => new(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)],
        [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);

    internal static Task<IReadOnlyDictionary<string, double[]>> Read() => EditPointFitReference.Read();
}
