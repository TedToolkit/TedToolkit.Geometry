using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CurveBlendTests
{
    private static readonly SegmentRecord FirstLine = new(default, new(10, 0, 0));
    private static readonly SegmentRecord LastLine = new(new(20, 5, 0), new(30, 5, 0));
    private static readonly SegmentRecord ArcLine = new(new(-10, 14, 0), new(-20, 14, 0));
    private static readonly SplineCurveRecord Arc = new(2, [new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)],
        [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
    private static readonly SplineCurveRecord Stub = new(2, [default, default, new(10, 0, 0)], [0, 0, 0, 1, 1, 1], []);

    [Test]
    [Arguments("g0")]
    [Arguments("g1")]
    [Arguments("g2")]
    [Arguments("arc-to-line")]
    [Arguments("line-to-arc")]
    [Arguments("stationary-g0")]
    public async Task Should_match_native_controls_derivatives_and_contact(string scenario)
    {
        var order = scenario == "g0" ? CurveBlendContact.Position :
            scenario == "g2" ? CurveBlendContact.Curvature : CurveBlendContact.Tangent;
        (CurveRecord First, CurveBlendEnd FirstEnd, CurveRecord Last, CurveBlendEnd LastEnd) inputs = scenario switch
        {
            "arc-to-line" => (Arc, new(CurveEnd.End, CurveBlendContact.Curvature, .4), ArcLine, new(CurveEnd.Start, CurveBlendContact.Tangent, .4)),
            "line-to-arc" => (ArcLine, new(CurveEnd.Start, CurveBlendContact.Tangent, .15), Arc, new(CurveEnd.End, CurveBlendContact.Curvature, .65)),
            "stationary-g0" => (Stub, new(CurveEnd.Start, CurveBlendContact.Position, double.NaN), LastLine, new(CurveEnd.Start, CurveBlendContact.Tangent)),
            _ => (FirstLine, new(CurveEnd.End, order), LastLine, new(CurveEnd.Start, order)),
        };
        var record = CurveOperations.CreateBlend(inputs.First, inputs.FirstEnd, inputs.Last, inputs.LastEnd);
        var curve = (BSplineCurve)CurveConverter.ToKernel(record);
        var native = (await LoftCircleMatchingTests.ReadNative())["curve-blend-" + scenario];
        await Assert.That(curve.Degree).IsEqualTo((int)native[0]);
        await Assert.That(curve.DomainStart).IsEqualTo(0);
        await Assert.That(curve.DomainEnd).IsEqualTo(1);
        await Assert.That(curve.Weights.IsEmpty).IsTrue();
        var kernel = BSplineCurve.CreateBlend(CurveConverter.ToKernel(inputs.First), inputs.FirstEnd,
            CurveConverter.ToKernel(inputs.Last), inputs.LastEnd);
        await Assert.That((int)kernel.StartContinuity.Geometric).IsEqualTo(1 + (int)native[1]);
        await Assert.That((int)kernel.EndContinuity.Geometric).IsEqualTo(1 + (int)native[2]);

        var index = 3;
        for (var i = 0; i < curve.ControlPoints.Length; i++)
            await Compare(curve.ControlPoints[i].OffsetFrom(default));
        foreach (var parameter in new[] { 0d, .23, .5, .71, 1 })
        {
            var jet = curve.EvaluateJet(parameter, parameter == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            await Compare(jet.Position.OffsetFrom(default));
            await Compare(jet.FirstDerivative);
            await Compare(jet.SecondDerivative);
        }

        if (scenario is "arc-to-line" or "line-to-arc")
        {
            var arcFirst = scenario == "arc-to-line";
            var jet = curve.EvaluateJet(arcFirst ? 0 : 1, arcFirst ? SplineKnotSide.Right : SplineKnotSide.Left);
            await Assert.That(jet.TryGetFrenetFrame(out var frenet)).IsTrue();
            await Assert.That(frenet.Curvature).IsEqualTo(.1).Within(1e-10);
            await Assert.That(frenet.Normal.GetValueOrDefault().Y).IsEqualTo(-1d).Within(1e-10);
        }

        async Task Compare(Vector3d vector)
        {
            await Assert.That(vector.Subtract(new(native[index], native[index + 1], native[index + 2])).Length).IsLessThan(1e-9);
            index += 3;
        }
    }

    [Test]
    public async Task Should_refuse_stationary_tangents_coincident_ends_and_invalid_shape_factors()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["curve-blend-refusals"];
        await Assert.That(native).IsEquivalentTo(new[] { 1d, 1d, 1d, 1d, 1d });
        var finish = new CurveBlendEnd(CurveEnd.Start, CurveBlendContact.Tangent);
        var start = new CurveBlendEnd(CurveEnd.End, CurveBlendContact.Tangent);
        await Assert.That(() => CurveOperations.CreateBlend(Stub, finish, LastLine, finish)).Throws<ArgumentException>();
        await Assert.That(() => CurveOperations.CreateBlend(Stub, finish with { Contact = CurveBlendContact.Curvature }, LastLine, finish))
            .Throws<ArgumentException>();
        var touching = new SegmentRecord(FirstLine.End, LastLine.Start);
        await Assert.That(() => CurveOperations.CreateBlend(FirstLine, start, touching, finish)).Throws<ArgumentException>();
        foreach (var factor in new[] { 0d, double.PositiveInfinity })
            await Assert.That(() => CurveOperations.CreateBlend(FirstLine, start with { ShapeFactor = factor }, LastLine, finish))
                .Throws<ArgumentException>();
        await Assert.That(() => CurveOperations.CreateBlend(FirstLine, start, LastLine, finish, new(true)))
            .Throws<OperationCanceledException>();
    }
}
