using static TedToolkit.Geometry.Tests.SurfaceIntersectionsTests.TorusPairAssertions;

namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectParallelToriTests
{
    private const double Tolerance = 1e-6;
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Bounds2d Full = new(0, 0, Math.Tau, Math.Tau);
    private static readonly TorusSurface3d Ring = new(Frame3d.Identity, 5, 2);

    /// <summary>Verifies the connected spatial sections against pinned SolidCore, including native points on retained curves.</summary>
    [Test]
    [Arguments("offset", 0d, 1, 4)]
    [Arguments("offset-height", 1.5d, 2, 0)]
    public async Task Should_cover_native_sections(string fixture, double height, int components, int nativeTouching)
    {
        var other = new TorusSurface3d(Frame(new(2, 0, height), Z), 5, 2);
        var hit = SurfaceIntersections.IntersectParallelTori(Ring, Full, other, Full);
        var curves = hit.Curves.ToArray();
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(CountComponents(curves)).IsEqualTo(components);
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var name = $"parallel-tori-{fixture}";
        await Assert.That((int)native[name][1]).IsEqualTo(nativeTouching);
        for (var i = 0; i < (int)(native[name][0] + native[name][1]); i++)
        {
            var row = native[$"{name}-{i}"];
            for (var j = 1; j < row.Length; j += 3)
            {
                var p = new Point3d(row[j], row[j + 1], row[j + 2]);
                var gap = curves.Min(piece => SpatialGap(piece.Curve, p));
                await Close(gap, 0, 2e-5);
            }
        }
        await CheckLifts(hit);
    }

    /// <summary>Verifies that an outside contact and a contact inside the torus bore each produce one point.</summary>
    [Test]
    [Arguments(14d, 5d, 2d, 7d)]
    [Arguments(1.5d, 1d, .5d, 3d)]
    public async Task Should_return_the_isolated_supporting_contact(double offset, double major, double minor, double expectedX)
    {
        var other = new TorusSurface3d(Frame(new(offset, 0, 0), Z), major, minor);
        var hit = SurfaceIntersections.IntersectParallelTori(Ring, Full, other, Full);
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        await Close(hit.Points.ToArray().Single().Point.OffsetFrom(new(expectedX, 0, 0)).Length, 0, 1e-10);
        await CheckLifts(hit);
    }

    /// <summary>Verifies that a small offset change across contact gives a loop on one side and a gap on the other.</summary>
    [Test]
    [Arguments(14 - 1e-9, 1)]
    [Arguments(14 + 1e-9, 0)]
    public async Task Should_distinguish_a_small_loop_from_a_small_gap(double offset, int components)
    {
        var other = new TorusSurface3d(Frame(new(offset, 0, 0), Z), 5, 2);
        var hit = SurfaceIntersections.IntersectParallelTori(Ring, Full, other, Full);
        await Assert.That(CountComponents(hit.Curves.ToArray())).IsEqualTo(components);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await CheckLifts(hit);
    }

    /// <summary>Verifies the two isolated crossings when the height ranges share only one plane.</summary>
    [Test]
    public async Task Should_keep_two_crossings_in_a_shared_height_plane()
    {
        var other = new TorusSurface3d(Frame(new(2, 0, 4), Z), 5, 2);
        var hit = SurfaceIntersections.IntersectParallelTori(Ring, Full, other, Full);
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        var points = hit.Points.ToArray().OrderBy(sample => sample.Point.Y).ToArray();
        await Assert.That(points.Length).IsEqualTo(2);
        await Close(points[0].Point.OffsetFrom(new(1, -Math.Sqrt(24), 2)).Length, 0, 1e-10);
        await Close(points[1].Point.OffsetFrom(new(1, Math.Sqrt(24), 2)).Length, 0, 1e-10);
        await CheckLifts(hit);
    }

    /// <summary>Verifies the exact tangent meridian and the other branches that meet it.</summary>
    [Test]
    [Arguments(false, 0d)]
    [Arguments(true, -.4d)]
    public async Task Should_preserve_an_exact_common_meridian(bool reversesAxis, double phase)
    {
        var other = new TorusSurface3d(Frame(new(2, 0, 0), reversesAxis ? Z.Scale(-1) : Z), 3, 2, phase);
        var hit = SurfaceIntersections.IntersectParallelTori(Ring, Full, other, Full);
        var curves = hit.Curves.ToArray();
        var tangent = curves.Where(piece => piece.IsTangent).ToArray();
        await Assert.That(tangent.Length).IsGreaterThan(0);
        await Assert.That(curves.Length).IsGreaterThan(tangent.Length);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(CountComponents(curves)).IsEqualTo(1);
        foreach (var piece in tangent)
        {
            await Assert.That(piece.Curve.Degree).IsEqualTo(2);
            var point = piece.Curve.Evaluate(piece.Curve.DomainStart);
            await Close(point.Y, 0, 1e-10);
            await Close(double.Hypot(point.X - 5, point.Z), 2, 1e-10);
        }
        await Close(tangent.Sum(piece => piece.Curve.GetArcLength(relativeTolerance: 1e-10)), 4 * Math.PI, 1e-9);
        await CheckLifts(hit);
    }

    /// <summary>Verifies that a transverse turn close to a tube extremum remains connected across both sheets.</summary>
    [Test]
    public async Task Should_join_the_turn_close_to_a_tube_extremum()
    {
        const double separation = 4.84467532930182;
        const double height = 1.1344674374603048;
        const double majorA = 4.777641458333303;
        const double minorA = 5.682247233379948;
        const double majorB = 4.792512088917434;
        const double minorB = 4.13043687873978;
        var a = new TorusFaceLabel(Frame3d.Identity, majorA, minorA, -.8639210597363993);
        var b = new TorusFaceLabel(Frame(new(separation, 0, height), Z.Scale(-1)), majorB, minorB, .45278506121178597);
        var hit = SurfaceIntersections.IntersectParallelTori(a, Full, b, Full);
        var from = height - minorB;
        var to = from + 1e-5;
        for (var step = 0; step < 40; step++)
        {
            var mid = from + (to - from) / 2;
            var rhoA = Math.Sqrt(minorA * minorA - mid * mid) - majorA;
            var dz = mid - height;
            var rhoB = majorB + Math.Sqrt(Math.Max(0, minorB * minorB - dz * dz));
            if (rhoA + rhoB < separation)
                from = mid;
            else
                to = mid;
        }
        var z = (from + to) / 2;
        var x = Math.Sqrt(minorA * minorA - z * z) - majorA;
        var point = new Point3d(x, 0, z);
        var joins = hit.Curves.ToArray().Count(piece => piece.Curve.ControlPoints[0].OffsetFrom(point).Length < 1e-7 ||
            piece.Curve.ControlPoints[^1].OffsetFrom(point).Length < 1e-7);
        await Assert.That(joins).IsEqualTo(2);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await CheckLifts(hit);
    }

    /// <summary>Verifies the retained crossings at independent heights in two phased, clipped, antiparallel charts.</summary>
    [Test]
    public async Task Should_clip_each_transverse_sheet_to_both_angular_windows()
    {
        const double displacement = 1.5;
        const double phase = .7;
        var frame = Frame(new(2, 0, displacement), Z.Scale(-1));
        var second = new TorusSurface3d(frame, 5, 2, phase);
        var a = new Bounds2d(.15, .2, 5.5, 6.1);
        var b = new Bounds2d(.3, .05, 5.3, 5.9);
        var hit = SurfaceIntersections.IntersectParallelTori(Ring, a, second, b);
        var curves = hit.Curves.ToArray();
        var witnesses = 0;
        for (var i = 1; i < 64; i++)
        {
            var height = -.5 + 2.5 * i / 64;
            var dz = height - displacement;
            var ca = Math.Sqrt(4 - height * height);
            var cb = Math.Sqrt(4 - dz * dz);
            foreach (var signA in new[] { -1, 1 })
            foreach (var signB in new[] { -1, 1 })
            {
                var ra = 5 + signA * ca;
                var rb = 5 + signB * cb;
                var x = (ra * ra - rb * rb + 4) / 4;
                if (Math.Abs(x) > ra)
                    continue;
                var y = Math.Sqrt(ra * ra - x * x);
                foreach (var side in new[] { -1, 1 })
                {
                    var point = new Point3d(x, y * side, height);
                    var local = frame.ToLocal(point);
                    var uv = new Point2d(Wrap(Math.Atan2(point.Y, point.X)), Wrap(Math.Atan2(height, signA * ca)));
                    var otherUv = new Point2d(Wrap(Math.Atan2(local.Y, local.X)), Wrap(Math.Atan2(-dz, signB * cb) - phase));
                    if (!a.Contains(uv) || !b.Contains(otherUv))
                        continue;
                    await Close(curves.Min(piece => SpatialGap(piece.Curve, point)), 0, 2e-6);
                    witnesses++;
                }
            }
        }
        await Assert.That(witnesses).IsGreaterThan(20);
        await CheckLifts(hit);
    }

    private static int CountComponents(RadialSurfaceIntersectionCurve[] curves)
    {
        var groups = new List<List<Point3d>>();
        foreach (var piece in curves)
        {
            var a = piece.Curve.ControlPoints[0];
            var b = piece.Curve.ControlPoints[^1];
            var adjacent = groups.Where(group => group.Exists(p => p.OffsetFrom(a).Length <= Tolerance ||
                p.OffsetFrom(b).Length <= Tolerance)).ToArray();
            var combined = new List<Point3d> { a, b };
            foreach (var group in adjacent)
            {
                combined.AddRange(group);
                groups.Remove(group);
            }
            groups.Add(combined);
        }
        return groups.Count;
    }

    private static double Wrap(double angle) => angle < 0 ? angle + Math.Tau : angle;

    private static Frame3d Frame(Point3d origin, Vector3d axis) =>
        Frame3d.TryCreateFromStep(origin, axis, Y, out var frame) ? frame : throw new InvalidOperationException("Invalid test frame.");

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
