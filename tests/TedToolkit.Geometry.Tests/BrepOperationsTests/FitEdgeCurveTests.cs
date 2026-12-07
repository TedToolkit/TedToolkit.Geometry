using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FitEdgeCurveTests
{
    /// <summary>Checks trimmed geometry, refusal at the requested tolerance, and the distinction between measured and certified deviation.</summary>
    [Test]
    [Arguments("trim", 3, 3, 0d, true)]
    [Arguments("free", 2, 1, 5d, false)]
    [Arguments("refuse", 2, 1, 1e-6, false)]
    [Arguments("roundoff", 3, 1, 1e-9, true)]
    [Arguments("strict", 3, 1, 0d, true)]
    public async Task Should_match_the_native_edge_fit(string name, int degree, int spans, double tolerance, bool certified)
    {
        var straight = name is "roundoff" or "strict";
        CurveRecord source = straight ? new SegmentRecord(new(1, 2, 3), new(6, 2, 3)) : RebuildCurveReference.Wave;
        var range = straight ? new ParameterInterval(.2, .8) : new(2.5, 7.5);
        var body = CreateWire(source, range);
        var native = (await RebuildCurveReference.Read())[$"edgefit-{name}"];
        var fit = BrepOperations.FitEdgeCurve(body, new(0), degree, spans, tolerance);
        await Assert.That(fit.IsCertified).IsEqualTo(certified);
        await Assert.That(fit.Deviation).IsEqualTo(native[1]).Within(certified ? 2e-13 : 2e-8);
        if (native[0] == 1)
        {
            await Assert.That(fit.Curve).IsNull();
            await Assert.That(fit.Deviation).IsGreaterThan(tolerance);
            return;
        }

        await Assert.That(fit.Curve).IsNotNull();
        await EditPointFitReference.CheckRecord(fit.Curve!, native[2..]);
        var curve = CurveConverter.ToKernel(fit.Curve!);
        var original = CurveConverter.ToKernel(source);
        await Assert.That(curve.Evaluate(0).OffsetFrom(original.Evaluate(range.Min)).Length).IsLessThan(1e-12);
        await Assert.That(curve.Evaluate(1).OffsetFrom(original.Evaluate(range.Max)).Length).IsLessThan(1e-12);
        if (name == "trim")
            for (var i = 0; i <= 20; i++)
                await Assert.That(curve.Evaluate(i / 20d).OffsetFrom(original.Evaluate(range.Evaluate(i / 20d))).Length).IsLessThan(1e-12);
    }

    /// <summary>Checks refusal of a rational edge instead of fitting it as a polynomial.</summary>
    [Test]
    public async Task Should_refuse_an_edge_with_a_rational_form()
    {
        var record = CreateWire(RebuildCurveReference.Arc(), new(0, 1));
        await Assert.That((await RebuildCurveReference.Read())["edgefit-rational"].Single()).IsEqualTo(2d);
        Action fit = () => BrepOperations.FitEdgeCurve(record, new(0), 3, 1, 1e-3);
        await Assert.That(fit).Throws<NotSupportedException>();
    }

    private static BrepRecord CreateWire(CurveRecord curve, ParameterInterval range)
    {
        var geometry = CurveConverter.ToKernel(curve);
        var start = geometry.Evaluate(range.Min);
        var end = geometry.Evaluate(range.Max);
        return new(BrepRecord.CurrentVersion, [new(new(start.X, start.Y, start.Z), null), new(new(end.X, end.Y, end.Z), null)],
            [new(curve, range.Min, range.Max, 0, 1, false, null)], [], [], [new([], [0])], [new(true, false, [new(0, false)])]);
    }
}
