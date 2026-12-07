using TedToolkit.Geometry.Tests.BSplineCurveTests;

namespace TedToolkit.Geometry.Tests.CurveArcRecognitionTests;

internal sealed class TryRecognizeCircularArcTests
{
    /// <summary>Matches native circular-arc classification and the rejection of a straight spline.</summary>
    [Test]
    public async Task Should_recognize_the_arc_and_reject_the_line()
    {
        var rows = await AnalyticCurveReference.Read();
        var row = rows["known-arc"];
        await Assert.That(Frame3d.TryCreate(new(1, -2, 3), new(1, 0, 0), new(0, 1, 0), out var frame)).IsTrue();
        var source = new CircularArc3d(new(frame, 3), 0, Math.PI / 2);

        foreach (var curve in new ICurve3d[] { source, source.ToBSplineCurve() })
        {
            await Assert.That(curve.TryRecognizeCircularArc(1e-9, out var arc, sampleCount: 5)).IsEqualTo(row[0] == 1);
            await Assert.That(arc.Circle.Radius).IsEqualTo(row[1]).Within(1e-10);
            await Assert.That(arc.EndAngleRadians - arc.StartAngleRadians).IsEqualTo(row[2]).Within(1e-10);
            await AnalyticCurveReference.CheckPoint(arc.Circle.Center, row, 3);
            await AnalyticCurveReference.CheckPoint(arc.Circle.Frame.ZAxis.AsPoint(), row, 6);
        }
        var line = new LineSegment3d(default, new(2, 1, 0)).ToBSplineCurve();
        await Assert.That(line.TryRecognizeCircularArc(1e-9, out _, sampleCount: 5)).IsEqualTo(rows["not-an-arc"][0] == 1);
    }

    /// <summary>Rejects a proposed arc whose fitting stations cannot be evaluated, as in upstream issue 2009.</summary>
    [Test]
    public async Task Should_reject_a_curve_with_an_unevaluable_station()
    {
        await Assert.That(new UnevaluableCurve().TryRecognizeCircularArc(1e-6, out _)).IsFalse();
    }

    private sealed class UnevaluableCurve : ICurve3d
    {
        public double DomainStart => 0;
        public double DomainEnd => 1;

        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) =>
            throw new ArithmeticException("The curve has no finite point at the fitting station.");
    }
}
