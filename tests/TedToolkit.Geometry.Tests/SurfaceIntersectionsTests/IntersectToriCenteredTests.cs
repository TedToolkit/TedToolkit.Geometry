using static TedToolkit.Geometry.Tests.SurfaceIntersectionsTests.TorusPairAssertions;

namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectToriCenteredTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Full = new(0, 0, Math.Tau, Math.Tau);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Vector3d Tilt = new(.8, 0, .6);

    /// <summary>Verifies native spatial witnesses on both bisectors and in a trimmed pair of charts.</summary>
    [Test]
    [Arguments("orthogonal")]
    [Arguments("tilted")]
    [Arguments("clipped")]
    public async Task Should_cover_pinned_native_centered_sections(string fixture)
    {
        var frame = MakeFrame(fixture == "orthogonal" ? new(1, 0, 0) : Tilt);
        var a = new TorusSurface3d(Frame3d.Identity, 5, 2);
        var b = new TorusSurface3d(frame, 5, 2);
        var da = fixture == "clipped" ? new Bounds2d(Degrees(20), 0, Degrees(190), Degrees(350)) : Full;
        var db = fixture == "clipped" ? new Bounds2d(Degrees(30), Degrees(10), Degrees(165), Degrees(340)) : Full;
        var hit = SurfaceIntersections.IntersectTori(a, da, b, db);
        var curves = hit.Curves.ToArray();
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(hit.SupportingSurfacesCoincident).IsFalse();
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var name = $"centered-tori-{fixture}";
        for (var i = 0; i < (int)(native[name][0] + native[name][1]); i++)
        {
            var sample = native[$"{name}-{i}"];
            for (var j = 1; j < sample.Length; j += 3)
            {
                var p = new Point3d(sample[j], sample[j + 1], sample[j + 2]);
                await Close(curves.Min(piece => SpatialGap(piece.Curve, p)), 0, 2e-5);
            }
        }
        await CheckLifts(hit);
        if (fixture != "clipped")
            foreach (var y in new[] { -7d, -3d, 3d, 7d })
            {
                var p = new Point3d(0, y, 0);
                var incidence = curves.Count(piece => piece.Curve.ControlPoints[0].OffsetFrom(p).Length <= 1e-8 ||
                    piece.Curve.ControlPoints[^1].OffsetFrom(p).Length <= 1e-8);
                await Assert.That(incidence).IsEqualTo(4);
            }
    }

    /// <summary>Verifies closed angular clipping against independent meridian witnesses on both posed surfaces.</summary>
    [Test]
    [Arguments(5d, 2d, false)]
    [Arguments(1d, 2d, true)]
    public async Task Should_keep_both_clipped_charts_and_signed_tube_sheets(double major, double minor, bool reverseAxis)
    {
        const double phaseA = -.42;
        const double phaseB = .73;
        var frame = MakeFrame(reverseAxis ? Tilt.Scale(-1) : Tilt);
        var a = new TorusFaceLabel(Frame3d.Identity, major, minor, phaseA);
        var b = new TorusFaceLabel(frame, major, minor, phaseB);
        var da = new Bounds2d(-.6, .05, 5.5, 6.1);
        var db = new Bounds2d(.1, -.31, 5.9, 5.5);
        var hit = SurfaceIntersections.IntersectTori(a, da, b, db);
        var curves = hit.Curves.ToArray();
        var count = 0;
        foreach (var orientation in new[] { -1, 1 })
        {
            var normal = Z.Add(frame.ZAxis.Scale(orientation));
            for (var i = 1; i < 100; i++)
            {
                var u = da.U.Evaluate(i / 100d);
                var c = normal.X * Math.Cos(u) + normal.Y * Math.Sin(u);
                var ratio = -major * c / (minor * double.Hypot(c, normal.Z));
                if (Math.Abs(ratio) >= 1)
                    continue;
                foreach (var sign in new[] { -1, 1 })
                {
                    var polar = Math.Atan2(normal.Z, c) + sign * Math.Acos(ratio);
                    var v = da.Min.Y + Wrap(polar - phaseA - da.Min.Y);
                    if (v > da.Max.Y)
                        continue;
                    var radius = major + minor * Math.Cos(polar);
                    var point = new Point3d(radius * Math.Cos(u), radius * Math.Sin(u), minor * Math.Sin(polar));
                    var other = frame.ToLocal(point);
                    var sheet = Math.Sign(radius);
                    var angle = Math.Atan2(sheet * other.Y, sheet * other.X);
                    var tube = Math.Atan2(other.Z, sheet * double.Hypot(other.X, other.Y) - major);
                    if (!db.Contains(new(db.Min.X + Wrap(angle - db.Min.X), db.Min.Y + Wrap(tube - phaseB - db.Min.Y))))
                        continue;
                    await Close(curves.Min(piece => SpatialGap(piece.Curve, point)), 0, 2e-6);
                    count++;
                }
            }
        }
        await Assert.That(count).IsGreaterThan(20);
        await CheckLifts(hit);
    }

    /// <summary>Verifies that a horn pole remains shared even when the two sweep windows exclude its other sections.</summary>
    [Test]
    public async Task Should_return_the_collapsed_horn_pole()
    {
        var a = new TorusFaceLabel(Frame3d.Identity, 2, 2, 0);
        var b = new TorusFaceLabel(MakeFrame(Tilt), 2, 2, 0);
        var hit = SurfaceIntersections.IntersectTori(a, new(.05, 3.13, .2, 3.15), b, new(2, 3.13, 2.5, 3.15));
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        await Close(hit.Points.ToArray().Single().Point.OffsetFrom(default).Length, 0, 1e-12);
        await CheckLifts(hit);
    }

    /// <summary>Verifies that a small but nonzero axis angle retains the two bisectors and the common endpoints.</summary>
    [Test]
    public async Task Should_keep_sections_when_the_axes_are_nearly_parallel()
    {
        const double angle = 1e-6;
        var a = new TorusSurface3d(Frame3d.Identity, 5, 2);
        var b = new TorusSurface3d(MakeFrame(new(Math.Sin(angle), 0, Math.Cos(angle))), 5, 2);
        var hit = SurfaceIntersections.IntersectTori(a, Full, b, Full, Tolerance);
        await Assert.That(hit.SupportingSurfacesCoincident).IsFalse();
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var curves = hit.Curves.ToArray();
        var aMid = new Point3d(7 * Math.Cos(angle / 2), 0, -7 * Math.Sin(angle / 2));
        var bMid = new Point3d(0, 5, 2);
        await Close(curves.Min(piece => SpatialGap(piece.Curve, aMid)), 0, 2e-5);
        await Close(curves.Min(piece => SpatialGap(piece.Curve, bMid)), 0, 2e-5);
        await CheckLifts(hit);
    }

    private static Frame3d MakeFrame(Vector3d axis) =>
        Frame3d.TryCreateFromStep(default, axis, Y, out var frame) ? frame : throw new InvalidOperationException("Invalid test frame.");

    private static double Wrap(double angle)
    {
        var value = angle % Math.Tau;
        return value < 0 ? value + Math.Tau : value;
    }

    private static double Degrees(double angle) => angle * Math.PI / 180;
    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
