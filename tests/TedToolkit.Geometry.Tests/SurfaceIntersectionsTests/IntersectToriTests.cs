using static TedToolkit.Geometry.Tests.SurfaceIntersectionsTests.TorusPairAssertions;

namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectToriTests
{
    private static readonly Bounds2d Full = new(0, 0, Math.Tau, Math.Tau);
    private static readonly TorusSurface3d First = new(Frame3d.Identity, 5, 2);
    private static readonly Vector3d Tilt = new(.8, 0, .6);
    private const double Tolerance = 1e-6;

    /// <summary>Verifies native witnesses, section connectivity, and both parameter lifts for nonparallel torus pairs.</summary>
    [Test]
    [Arguments("centered-unequal", 0, 0, 2)]
    [Arguments("skew", 1, .7, 3)]
    [Arguments("gap", 1, 19, 0)]
    [Arguments("skew-clipped", 1, .7, 1)]
    [Arguments("centered-unequal-clipped", 0, 0, 1)]
    public async Task Should_cover_pinned_native_spatial_sections(string fixture, double x, double y, int components)
    {
        var second = new TorusSurface3d(Frame(new(x, y, 0), Tilt, new(0, 1, 0)), 4, 1.5);
        var clipped = fixture.EndsWith("-clipped", StringComparison.Ordinal);
        var da = clipped ? new Bounds2d(Degrees(20), 0, Degrees(190), Degrees(350)) : Full;
        var db = clipped ? new Bounds2d(Degrees(30), Degrees(10), Degrees(165), Degrees(340)) : Full;
        var hit = SurfaceIntersections.IntersectTori(First, da, second, db);
        var curves = hit.Curves.ToArray();
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(CountComponents(curves)).IsEqualTo(components);
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var name = $"spatial-tori-{fixture}";
        for (var i = 0; i < (int)native[name][0]; i++)
        {
            var row = native[$"{name}-{i}"];
            for (var j = 1; j < row.Length; j += 3)
            {
                var p = new Point3d(row[j], row[j + 1], row[j + 2]);
                await Close(curves.Min(curve => SpatialGap(curve.Curve, p)), 0, 2e-5);
            }
        }
        await CheckLifts(hit);
    }

    /// <summary>Verifies that a skew pair has one exact support contact between a gap and a small lens.</summary>
    [Test]
    [Arguments(12.5, 0, 1)]
    [Arguments(12.5 - 1e-7, 1, 0)]
    [Arguments(12.5 + 1e-7, 0, 0)]
    public async Task Should_distinguish_support_contact_from_a_nearby_loop(double separation, int components, int points)
    {
        var second = new TorusSurface3d(Frame(new(0, separation, 0), Tilt, new(0, 1, 0)), 4, 1.5);
        var hit = SurfaceIntersections.IntersectTori(First, Full, second, Full);
        await Assert.That(hit.Points.Length).IsEqualTo(points);
        await Assert.That(CountComponents(hit.Curves.ToArray())).IsEqualTo(components);
        if (points != 0)
            await Close(hit.Points.ToArray().Single().Point.OffsetFrom(new(0, 7, 0)).Length, 0, 1e-12);
        await CheckLifts(hit);
    }

    /// <summary>Verifies exact bore contact and the gap and loop on either side of it.</summary>
    [Test]
    [Arguments(1.5, 0, 1, false)]
    [Arguments(1.5, 0, 1, true)]
    [Arguments(1.5 - 1e-7, 0, 0, false)]
    [Arguments(1.5 + 1e-7, 1, 0, false)]
    public async Task Should_retain_one_contact_at_the_bore(double separation, int components, int points, bool swap)
    {
        var inner = new TorusSurface3d(Frame(new(0, separation, 0), Tilt, new(0, 1, 0)), 1, .5);
        var hit = swap ? SurfaceIntersections.IntersectTori(inner, Full, First, Full) :
            SurfaceIntersections.IntersectTori(First, Full, inner, Full);
        await Assert.That(hit.Points.Length).IsEqualTo(points);
        await Assert.That(CountComponents(hit.Curves.ToArray())).IsEqualTo(components);
        if (points != 0)
            await Close(hit.Points.ToArray().Single().Point.OffsetFrom(new(0, 3, 0)).Length, 0, 1e-12);
        await CheckLifts(hit);
    }

    /// <summary>Verifies the two equatorial contacts of concentric tori at the bore limit.</summary>
    [Test]
    public async Task Should_keep_both_concentric_bore_contacts()
    {
        var inner = new TorusSurface3d(Frame(default, Tilt, new(0, 1, 0)), 2.25, .75);
        var hit = SurfaceIntersections.IntersectTori(First, Full, inner, Full);
        var points = hit.Points.ToArray().OrderBy(point => point.Point.Y).ToArray();
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        await Assert.That(points.Length).IsEqualTo(2);
        await Close(points[0].Point.OffsetFrom(new(0, -3, 0)).Length, 0, 1e-12);
        await Close(points[1].Point.OffsetFrom(new(0, 3, 0)).Length, 0, 1e-12);
        await CheckLifts(hit);
    }

    /// <summary>Verifies that the general entry point also returns the exact aligned sections and overlap boundaries.</summary>
    [Test]
    public async Task Should_use_the_exact_aligned_sections()
    {
        var da = new Bounds2d(0, 0, 1, 1);
        var db = new Bounds2d(.5, .5, 1.5, 1.5);
        var hit = SurfaceIntersections.IntersectTori(First, da, First, db);
        await Assert.That(hit.SupportingSurfacesCoincident).IsTrue();
        await Assert.That(hit.Overlaps.Length).IsEqualTo(1);
        await Assert.That(hit.Curves.Length).IsEqualTo(4);
        await CheckLifts(hit);
    }

    /// <summary>Verifies that folded sections on posed spindle charts have no detached copies of turning roots.</summary>
    [Test]
    public async Task Should_follow_the_fold_without_creating_isolated_points()
    {
        var a = Frame(new(29, -33, 45), new(-.6931478268206581, .09209188676763162, -.7148882252250185),
            new(-.4217265413931767, -.8561406064121291, .2986134396453403));
        var b = Frame(new(27.97446890818528, -35.126571161514235, 44.05877653652564),
            new(.6171173277367771, .6159186334132725, -.48970444231326526),
            new(-.5573828162276137, -.09711996627702865, -.8245557035910449));
        var first = new TorusFaceLabel(a, 3.435596573555654, 3.9509360595890017, -1.355495126124008);
        var second = new TorusFaceLabel(b, 2.9469849231406045, 3.6837311539257556, 2.09260661530803);
        var da = new Bounds2d(.07626353895802356, -1.748040323652767, 6.35944884613761, 4.535144983526819);
        var db = new Bounds2d(2.2650551908379777, 1.2490255750302697, 8.548240498017563, 7.532210882209856);
        var hit = SurfaceIntersections.IntersectTori(first, da, second, db);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(hit.Curves.Length).IsGreaterThan(0);
        await CheckLifts(hit);
    }

    /// <summary>Verifies that the positive and negative signed radii both contribute sections on a spindle.</summary>
    [Test]
    public async Task Should_return_sections_on_both_spindle_sheets()
    {
        var first = new TorusFaceLabel(Frame3d.Identity, 5, 2, 0);
        var b = Frame(new(7, 0, 0), new(1, 0, 0), new(0, 0, -1));
        var second = new TorusFaceLabel(b, 1, 2, 0);
        var hit = SurfaceIntersections.IntersectTori(first, Full, second, Full);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var sheetSigns = hit.Curves.ToArray().Select(curve =>
        {
            var t = (curve.Curve.DomainStart + curve.Curve.DomainEnd) * .5;
            var point = b.ToLocal(curve.Curve.Evaluate(t));
            var radius = double.Hypot(point.X, point.Y);
            var positive = Math.Abs(double.Hypot(radius - second.MajorRadius, point.Z) - second.MinorRadius);
            var negative = Math.Abs(double.Hypot(radius + second.MajorRadius, point.Z) - second.MinorRadius);
            return positive < negative;
        }).ToHashSet();
        await Assert.That(sheetSigns.Count).IsEqualTo(2);
        await CheckLifts(hit);
    }

    /// <summary>Verifies that a fixed horn pole and its joining branches survive a narrow tube clip.</summary>
    [Test]
    public async Task Should_join_the_horn_pole_without_detached_trim_points()
    {
        var a = new TorusFaceLabel(Frame3d.Identity, 2, 2, 0);
        var b = new TorusFaceLabel(Frame(new(0, 5.5, 0), Tilt, new(0, 1, 0)), 4, 1.5, 0);
        var hit = SurfaceIntersections.IntersectTori(a, new(0, 3.137, Math.Tau, 3.147), b, Full);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var joins = hit.Curves.ToArray().Count(piece => piece.Curve.ControlPoints[0].OffsetFrom(default).Length <= 1e-8 ||
            piece.Curve.ControlPoints[^1].OffsetFrom(default).Length <= 1e-8);
        await Assert.That(joins).IsGreaterThan(1);
        await CheckLifts(hit);
    }

    /// <summary>Verifies the isolated common pole of two unequally sized horn tori in a narrow angular window.</summary>
    [Test]
    public async Task Should_keep_the_pole_of_two_horn_tori()
    {
        var a = new TorusFaceLabel(Frame3d.Identity, 2, 2, 0);
        var b = new TorusFaceLabel(Frame(default, Tilt, new(0, 1, 0)), 1.5, 1.5, 0);
        var hit = SurfaceIntersections.IntersectTori(a, new(0, 3.137, Math.Tau, 3.147), b, Full);
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        await Close(hit.Points.ToArray().Single().Point.OffsetFrom(default).Length, 0, 1e-12);
        await CheckLifts(hit);
    }

    /// <summary>Verifies a whole common meridian and the tangent or crossing classification on the second torus.</summary>
    [Test]
    [Arguments("meridian", true)]
    [Arguments("inner-latitude", true)]
    [Arguments("crossing-latitude", false)]
    public async Task Should_trace_the_common_circle_alongside_other_sections(string fixture, bool tangent)
    {
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        var second = fixture switch
        {
            "meridian" => new TorusSurface3d(Frame(new(5, 0, -4), new(1, 0, 0), z), 4, 2),
            "inner-latitude" => new TorusSurface3d(Frame(new(5, 0, 0), y, z), 3, 1),
            _ => new TorusSurface3d(Frame(new(5, -1, 0), y, z), 2, 1),
        };
        var hit = SurfaceIntersections.IntersectTori(First, Full, second, Full);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var curves = hit.Curves.ToArray();
        var common = curves.Where(piece => piece.Curve.ControlPoints.ToArray().All(point => Math.Abs(point.Y) < 1e-10))
            .ToArray();
        await Assert.That(common.Length).IsGreaterThan(0);
        await Assert.That(common.All(piece => piece.IsTangent == tangent)).IsTrue();
        await Close(common.Sum(piece => piece.Curve.GetArcLength(relativeTolerance: 1e-9)), 4 * Math.PI, 1e-6);
        if (fixture != "inner-latitude")
            await Assert.That(curves.Length).IsGreaterThan(common.Length);
        await CheckLifts(hit);
    }

    private static int CountComponents(RadialSurfaceIntersectionCurve[] curves)
    {
        var groups = new List<List<Point3d>>();
        foreach (var curve in curves)
        {
            var from = curve.Curve.ControlPoints[0];
            var to = curve.Curve.ControlPoints[^1];
            var adjacent = groups.Where(group => group.Exists(p => p.OffsetFrom(from).Length <= Tolerance ||
                p.OffsetFrom(to).Length <= Tolerance)).ToArray();
            var combined = new List<Point3d> { from, to };
            foreach (var group in adjacent)
            {
                combined.AddRange(group);
                groups.Remove(group);
            }
            groups.Add(combined);
        }
        return groups.Count;
    }

    private static Frame3d Frame(Point3d origin, Vector3d axis, Vector3d x) =>
        Frame3d.TryCreateFromStep(origin, axis, x, out var frame) ? frame : throw new InvalidOperationException("Invalid test frame.");

    private static double Degrees(double angle) => angle * Math.PI / 180;

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
