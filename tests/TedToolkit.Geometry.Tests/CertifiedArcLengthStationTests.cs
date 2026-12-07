using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedArcLengthStationTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_enclose_the_saved_native_station_on_a_rational_quarter_circle(bool backward)
    {
        var weight = Math.Sqrt(.5);
        var quarter = new BSplineCurve(2, [new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)],
            [0, 0, 0, 1, 1, 1], [1, weight, 1]);
        var native = (await SolidCoreReference.ReadObservations("curve_datums", "TEDTOOLKIT_CURVE_DATUMS_REFERENCE"))["along-rational"];
        await Assert.That(native[0]).IsEqualTo(1);
        var wanted = new Point3d(native[1], native[2], native[3]);
        var distance = backward ? -10 * Math.PI / 3 : 5 * Math.PI / 3;
        const double accuracy = 1e-5;
        var found = quarter.TryEncloseParameterAtLength(new(0, 1), backward ? 1 : 0, distance, accuracy, out var station);
        await Assert.That(found).IsTrue();
        await Assert.That(station.PastEnd).IsFalse();
        var ratio = 2 - Math.Sqrt(3);
        var parameter = ratio / (weight + ratio * (1 - weight));
        await Assert.That(station.ParameterBounds.Contains(parameter)).IsTrue();
        await Assert.That(station.ErrorBound).IsLessThanOrEqualTo(accuracy);
        var exact = new Point3d(5 * Math.Sqrt(3), 5, 0);
        var actual = quarter.Evaluate(station.Parameter);
        await Assert.That(actual.OffsetFrom(exact).Length).IsLessThanOrEqualTo(station.ErrorBound + 1e-12);
        await Assert.That(actual.OffsetFrom(wanted).Length).IsLessThanOrEqualTo(accuracy + native[7]);
        var portable = CurveOperations.TryEncloseParameterAtLength(CurveConverter.ToRecord(quarter), new(0, 1),
            backward ? 1 : 0, distance, accuracy, out var fromRecord);
        await Assert.That(portable).IsTrue();
        await Assert.That(fromRecord).IsEqualTo(station);
    }

    [Test]
    public async Task Should_report_the_directed_endpoint_and_its_rounding_after_an_overrun()
    {
        var segment = new LineSegment3d(new(0, 0, 0), new(10, 0, 0));
        var interval = new ParameterInterval(.2, .8);
        var found = segment.TryEncloseParameterAtLength(interval, .6, -3, 1e-8, out var station);
        await Assert.That(found).IsTrue();
        await Assert.That(station.ParameterBounds.Contains(.3)).IsTrue();
        await Assert.That(station.PastEnd).IsFalse();

        var overrun = segment.TryEncloseParameterAtLength(interval, .6, -5, 1e-8, out var past);
        await Assert.That(overrun).IsTrue();
        await Assert.That(past.PastEnd).IsTrue();
        await Assert.That(past.Parameter).IsEqualTo(.2);
        await Assert.That(past.ParameterBounds).IsEqualTo(new ParameterInterval(.2));
        await Assert.That(past.ErrorBound).IsLessThanOrEqualTo(1e-8);
    }
}
