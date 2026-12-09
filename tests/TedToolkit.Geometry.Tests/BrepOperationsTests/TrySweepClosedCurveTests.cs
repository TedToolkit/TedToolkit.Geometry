namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

internal sealed class TrySweepClosedCurveTests
{
    /// <summary>Keeps the first authored loop as material and refuses the empty reverse subtraction.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_apply_the_closed_curve_sweep_in_authored_profile_order(bool hasSecondLoop, bool holeFirst)
    {
        // solidcore-ops/src/sweep.rs::curve_sweep, the closed 60 by 40 rounded rectangle example.
        var outer = Rectangle(2, 1);
        var hole = Rectangle(1, .5);
        CurveRecord[] profile = hasSecondLoop ? (holeFirst ? [.. hole, .. outer] : [.. outer, .. hole]) : outer;

        var success = BrepOperations.TrySweepClosedCurve(profile, RoundedRectangle(), out var swept, out var placements, out var route);
        if (holeFirst)
        {
            await Assert.That(success).IsFalse();
            await Assert.That(swept).IsNull();
            await Assert.That(placements).IsEqualTo(default(SweepPathPlacements));
            await Assert.That(route).IsEqualTo(default(SweepRoute));
            return;
        }
        if (!success || swept is null)
            throw new InvalidOperationException("The closed curve sweep did not produce a portable solid.");

        swept.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(swept, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, hasSecondLoop ? 1 : 0));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo((hasSecondLoop ? 6 : 8) * (136 + 16 * Math.PI)).Within(1e-7);
        await Assert.That(route is SweepRoute.Curve or SweepRoute.Segmented).IsTrue();
        Point3d start = new(0, -20, 0);
        await Assert.That(placements.Start.Transform(start).OffsetFrom(start).Length).IsLessThanOrEqualTo(1e-9);
        await Assert.That(placements.End.Transform(start).OffsetFrom(start).Length).IsLessThanOrEqualTo(1e-9);
    }

    /// <summary>Keeps the sampled middle station when the exact retry has a different half-arc-length station.</summary>
    [Test]
    public async Task Should_keep_the_sampled_middle_when_the_closed_perimeter_starts_off_center()
    {
        const double seam = 17;
        CurveRecord[] profile = [.. Rectangle(2, 1, seam), .. Rectangle(1, .5, seam)];
        var success = BrepOperations.TrySweepClosedCurve(profile, RoundedRectangle(seam), out _, out var placements, out var route);

        await Assert.That(success).IsTrue();
        await Assert.That(route).IsEqualTo(SweepRoute.Segmented);
        Point3d start = new(seam, -20, 0);
        // Mirrored groups contribute the same number of stations. The top line has four sites and the middle uses site 2.
        Point3d sampled = new(-22d / 3, 20, 0);
        Point3d halfLength = new(-seam, 20, 0);
        var actual = placements.Middle.Transform(start);
        await Assert.That(actual.OffsetFrom(sampled).Length).IsLessThanOrEqualTo(1e-8);
        await Assert.That(actual.OffsetFrom(halfLength).Length).IsGreaterThan(9);
    }

    private static CurveRecord[] Rectangle(double width, double height, double seam = 0)
    {
        Coordinate3 a = new(seam, -20 - width, -height), b = new(seam, -20 + width, -height);
        Coordinate3 c = new(seam, -20 + width, height), d = new(seam, -20 - width, height);
        return [new SegmentRecord(a, b), new SegmentRecord(b, c), new SegmentRecord(c, d), new SegmentRecord(d, a)];
    }

    private static SweepCurveRange[] RoundedRectangle(double seam = 0) =>
        [Line(seam, -20, 22, -20), Corner(22, -12, new(0, -1, 0)),
        Line(30, -12, 30, 12), Corner(22, 12, new(1, 0, 0)),
        Line(22, 20, -22, 20), Corner(-22, 12, new(0, 1, 0)),
        Line(-30, 12, -30, -12), Corner(-22, -12, new(-1, 0, 0)), Line(-22, -20, seam, -20)];

    private static SweepCurveRange Line(double x0, double y0, double x1, double y1) =>
        new(new SegmentRecord(new(x0, y0, 0), new(x1, y1, 0)), 0, 1);

    private static SweepCurveRange Corner(double x, double y, Coordinate3 radial) =>
        new(new CircleRecord(new(x, y, 0), radial, new(-radial.Y, radial.X, 0), 8), 0, Math.PI / 2);
}
