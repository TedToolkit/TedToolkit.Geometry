using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedArcTests
{
    [Test]
    [Arguments("partial")]
    [Arguments("full")]
    [Arguments("small")]
    [Arguments("near-frame")]
    [Arguments("skew")]
    [Arguments("nonunit")]
    [Arguments("parallel")]
    [Arguments("large-sweep")]
    [Arguments("reversed")]
    [Arguments("zero-sweep")]
    [Arguments("zero-radius")]
    [Arguments("invalid")]
    public async Task Should_match_arc_construction_before_normalizing_a_circle_record(string name)
    {
        var center = new Point3d(1, 2, 3);
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var radius = 1d;
        var start = 0d;
        var end = 1d;
        switch (name)
        {
            case "partial" or "full":
                (x, y, radius) = (new(0, 1, 0), new(0, 0, 1), 5);
                (start, end) = name == "partial" ? (.25, 2d) : (0d, Math.Tau);
                break;
            case "small": (radius, end) = (1e-9, 1e-9); break;
            case "near-frame": (x, y, radius, end) = (new(1 + 8e-15, 0, 0), new(8e-15, 1, 0), 1e6, 2); break;
            case "skew": (y, radius, end) = (new(5e-10, 1, 0), 1e6, 2); break;
            case "nonunit": x = new(2, 0, 0); break;
            case "parallel": y = x; break;
            case "large-sweep": end = Math.Tau + 1e-9; break;
            case "reversed": (start, end) = (1, 0); break;
            case "zero-sweep": start = end; break;
            case "zero-radius": radius = 0; break;
            case "invalid": radius = double.NaN; break;
        }

        var record = new CircleRecord(new(center.X, center.Y, center.Z), new(x.X, x.Y, x.Z), new(y.X, y.Y, y.Z), radius);
        var expected = (await CurvatureSampleReference.Read())[$"certified-arc-{name}"];
        var converted = CurveConverter.TryToCircularArc(record, start, end, out var arc);
        await Assert.That(converted).IsEqualTo(expected[0] == 1);
        await Assert.That(CircularArc3d.TryCreateFromCircleFrame(center, x, y, radius, start, end, out var direct)).IsEqualTo(converted);
        if (!converted)
            return;
        await Assert.That(arc).IsEqualTo(direct);
        await Compare(arc, expected);
        var angle = .5 * (start + end);
        await Assert.That(arc.TryEvaluateWithErrorBound(angle, 0, out var sample, out var bound)).IsTrue();
        var witness = center.Along(x, radius * Math.Cos(angle)).Along(y, radius * Math.Sin(angle));
        await Assert.That(sample.OffsetFrom(witness).Length).IsLessThanOrEqualTo(bound);
    }

    [Test]
    [Arguments("valid", 0, 3, 0, 0, 0, 5)]
    [Arguments("almost", 0, 0, 1, 1, 0, .5e-9)]
    [Arguments("oblique", 0, 0, 1, 1, 0, 2e-9)]
    [Arguments("collapsed", 0, 0, 0, 1, 0, 0)]
    public async Task Should_match_axis_reference_checks_and_bounded_arc_evaluation(string name, double ax, double ay, double az,
        double rx, double ry, double rz)
    {
        var row = (await CurvatureSampleReference.Read())[$"certified-axis-{name}"];
        var found = CircularArc3d.TryCreateFromAxis(new(1, 2, 3), new(ax, ay, az), new(rx, ry, rz), 5, -.25, 1.5, out var arc);
        await Assert.That(found).IsEqualTo(row[0] == 1);
        if (found)
            await Compare(arc, row);
    }

    [Test]
    public async Task Should_reject_unproved_frames_and_invalid_angular_error()
    {
        await Assert.That(Frame3d.TryCreate(default, new(1, 0, 0), new(5e-13, 1, 0), out var relaxed)).IsTrue();
        var loose = new CircularArc3d(new(relaxed, 1), 0, 1);
        await Assert.That(loose.TryEvaluateWithErrorBound(0, 0, out _, out _)).IsFalse();
        var arc = new CircularArc3d(new(Frame3d.Identity, 1), 0, 1);
        await Assert.That(arc.TryEvaluateWithErrorBound(0, -1, out _, out _)).IsFalse();
        await Assert.That(arc.TryEvaluateWithErrorBound(double.NaN, 0, out _, out _)).IsFalse();
        await Assert.That(arc.TryEvaluateWithErrorBound(.5, .01, out var sample, out var bound)).IsTrue();
        await Assert.That(sample.OffsetFrom(arc.Circle.Evaluate(.51)).Length).IsLessThan(bound);
        var huge = new CircularArc3d(new(Frame3d.Identity, 1e308), 0, 1);
        await Assert.That(huge.TryEvaluateWithErrorBound(.5, 0, out _, out var hugeBound)).IsTrue();
        await Assert.That(double.IsFinite(hugeBound)).IsTrue();
    }

    private static async Task Compare(CircularArc3d arc, double[] row)
    {
        await Assert.That(arc.Circle.Radius).IsEqualTo(row[1]);
        await Assert.That(arc.StartAngleRadians).IsEqualTo(row[2]);
        await Assert.That(arc.EndAngleRadians).IsEqualTo(row[3]);
        await Assert.That(arc.Circle.Frame.XAxis.Subtract(new(row[4], row[5], row[6])).Length).IsLessThan(1e-14);
        await Assert.That(arc.Circle.Frame.ZAxis.Subtract(new(row[7], row[8], row[9])).Length).IsLessThan(1e-14);
        var probes = new[] { (arc.StartAngleRadians, 0d), (.5 * (arc.StartAngleRadians + arc.EndAngleRadians), 2e-9), (arc.EndAngleRadians, 1e-12) };
        for (var i = 0; i < probes.Length; i++)
        {
            var (angle, error) = probes[i];
            await Assert.That(arc.TryEvaluateWithErrorBound(angle, error, out var point, out var bound)).IsTrue();
            var offset = 10 + 4 * i;
            var expected = new Point3d(row[offset], row[offset + 1], row[offset + 2]);
            await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(Math.Max(1e-12, arc.Circle.Radius * 1e-13));
            await Assert.That(bound).IsEqualTo(row[offset + 3]).Within(row[offset + 3] * 1e-13);
        }
    }
}
