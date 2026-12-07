namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectCoaxialToriTests
{
    private const double Tolerance = 1e-6;
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Bounds2d Full = new(0, 0, Math.Tau, Math.Tau);
    private static readonly TorusSurface3d Ring = new(Frame3d.Identity, 5, 2);

    /// <summary>Verifies the spatial sections, tangencies, and clipped lifts against pinned SolidCore scenes.</summary>
    [Test]
    [Arguments("transverse", 5d, 2d, 1.5d, 2)]
    [Arguments("external-tangent", 5d, 2d, 4d, 1)]
    [Arguments("gap", 5d, 2d, 5d, 0)]
    [Arguments("unequal", 4d, 1.5d, .5d, 2)]
    [Arguments("contained", 5d, 1d, .5d, 0)]
    [Arguments("clipped", 5d, 2d, 1.5d, 2)]
    [Arguments("ring-spindle-gap", 1d, 2d, .5d, 0)]
    public async Task Should_match_native_latitudes(string fixture, double major, double minor, double height, int latitudes)
    {
        var firstDomain = fixture == "clipped" ? new Bounds2d(Degrees(20), 0, Degrees(190), Degrees(350)) : Full;
        var secondDomain = fixture == "clipped" ? new Bounds2d(Degrees(30), Degrees(10), Degrees(165), Degrees(340)) : Full;
        var secondFrame = Frame(new(0, 0, height), Z, Y);
        var hit = SurfaceIntersections.IntersectCoaxialTori(new TorusFaceLabel(Ring.Frame, 5, 2, 0), firstDomain,
            new TorusFaceLabel(secondFrame, major, minor, 0), secondDomain);
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"coaxial-tori-{fixture}";
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Select(curve => Math.Round(Radius(curve.Curve.ControlPoints[0]), 10)).Distinct().Count())
            .IsEqualTo(latitudes);
        await Assert.That(hit.Points.Length).IsEqualTo((int)native[key][1]);
        await Assert.That(curves.Any(curve => curve.IsTangent)).IsEqualTo(native[key][2] > 0);
        for (var i = 0; i < (int)native[key][0]; i++)
        {
            var row = native[$"{key}-{i}"];
            for (var j = 1; j < row.Length; j += 3)
            {
                var point = new Point3d(row[j], row[j + 1], row[j + 2]);
                var angle = Math.Atan2(point.Y, point.X) - firstDomain.Min.X;
                angle = angle < -1e-12 ? angle + Math.Tau : Math.Max(0, angle);
                var parameters = hit.FirstSurface.ToSplineParameters(new(Math.Min(angle, firstDomain.Width), 0));
                var gap = curves.Where(curve => curve.IsTangent == (row[0] == 1) &&
                        parameters.X >= curve.Curve.DomainStart - 1e-12 && parameters.X <= curve.Curve.DomainEnd + 1e-12)
                    .Select(curve => curve.Curve.Evaluate(Math.Clamp(parameters.X, curve.Curve.DomainStart, curve.Curve.DomainEnd))
                        .OffsetFrom(point).Length).DefaultIfEmpty(double.PositiveInfinity).Min();
                await Close(gap, 0, 3e-5);
            }
        }
        if (fixture == "clipped")
            foreach (var curve in curves)
                await Close(curve.Curve.GetArcLength(relativeTolerance: 1e-10),
                    Radius(curve.Curve.ControlPoints[0]) * Degrees(70), 1e-9);
        await CheckLifts(hit);
    }

    /// <summary>Verifies that crossing latitudes stay distinct on approach to axial tangency.</summary>
    [Test]
    public async Task Should_keep_close_crossings_separate()
    {
        const double height = 4 - 1e-10;
        var other = new TorusSurface3d(Frame3d.Identity.Translate(new(0, 0, height)), 5, 2);
        var hit = SurfaceIntersections.IntersectCoaxialTori(Ring, Full, other, Full);
        var curves = hit.Curves.ToArray().OrderBy(curve => curve.Curve.ControlPoints[0].X).ToArray();
        var offset = Math.Sqrt((2 - height / 2) * (2 + height / 2));
        await Assert.That(curves.Length).IsEqualTo(2);
        await Assert.That(curves.Any(curve => curve.IsTangent)).IsFalse();
        await Close(curves[0].Curve.ControlPoints[0].X, 5 - offset, 1e-10);
        await Close(curves[1].Curve.ControlPoints[0].X, 5 + offset, 1e-10);
        await CheckLifts(hit);
    }

    /// <summary>Verifies the common region and trim boundaries on antiparallel phased charts.</summary>
    [Test]
    public async Task Should_clip_coincident_surfaces_with_both_axes_reversed()
    {
        var secondFrame = Frame(default, Z.Scale(-1), new(Math.Cos(2), Math.Sin(2), 0));
        var reversed = new TorusSurface3d(secondFrame, 5, 2, -2.4);
        var hit = SurfaceIntersections.IntersectCoaxialTori(Ring, new(.2, .3, 1.9, 2.1), reversed, new(.4, .2, 1.7, 1.8));
        var overlap = hit.Overlaps.ToArray().Single();
        await Assert.That(hit.SupportingSurfacesCoincident).IsTrue();
        await Assert.That(overlap.ReversesAxes).IsTrue();
        await Assert.That(hit.Curves.Length).IsEqualTo(4);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var p = overlap.FirstDomain.Min;
        var q = overlap.SecondDomain.Max;
        await Close(hit.FirstSurface.Spline.Evaluate(p.X, p.Y).OffsetFrom(Ring.Evaluate(.3, .6)).Length, 0, 1e-11);
        await Close(hit.SecondSurface.Spline.Evaluate(q.X, q.Y).OffsetFrom(Ring.Evaluate(.3, .6)).Length, 0, 1e-11);
        await CheckLifts(hit);
    }

    /// <summary>Verifies that neither periodic seam contributes an edge to coincident whole tori.</summary>
    [Test]
    public async Task Should_omit_seam_boundaries_on_full_coincidence()
    {
        var other = new TorusSurface3d(Frame(default, Z, Y), 5, 2, .3);
        var hit = SurfaceIntersections.IntersectCoaxialTori(Ring, Full, other, Full);
        await Assert.That(hit.SupportingSurfacesCoincident).IsTrue();
        await Assert.That(hit.Overlaps.Length).IsEqualTo(4);
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
    }

    /// <summary>Verifies the closed lower-dimensional intersections of two trims on a common torus.</summary>
    [Test]
    [Arguments(1d, 0.2d, 1, 0)]
    [Arguments(1d, 1d, 0, 1)]
    [Arguments(1.2d, 0.2d, 0, 0)]
    public async Task Should_keep_only_actual_common_trim_edges_or_corners(double u, double v, int curves, int points)
    {
        var hit = SurfaceIntersections.IntersectCoaxialTori(Ring, new(0, 0, 1, 1), Ring, new(u, v, 2, 2));
        await Assert.That(hit.SupportingSurfacesCoincident).IsTrue();
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        await Assert.That(hit.Curves.Length).IsEqualTo(curves);
        await Assert.That(hit.Points.Length).IsEqualTo(points);
        await CheckLifts(hit);
    }

    /// <summary>Verifies both signs of the radial profiles when they give four distinct spindle latitudes.</summary>
    [Test]
    public async Task Should_keep_cross_sheet_spindle_latitudes()
    {
        var first = new TorusFaceLabel(Frame3d.Identity, 1, 2, 0);
        var second = new TorusFaceLabel(Frame3d.Identity.Translate(new(0, 0, .6)), .5, 2, 0);
        var hit = SurfaceIntersections.IntersectCoaxialTori(first, Full, second, Full);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Select(curve => Math.Round(curve.Curve.ControlPoints[0].Z, 10)).Distinct().Count()).IsEqualTo(4);
        foreach (var piece in curves)
        {
            var p = piece.Curve.ControlPoints[0];
            var r = Radius(p);
            var firstError = Math.Min(Math.Abs(double.Hypot(r - 1, p.Z) - 2), Math.Abs(double.Hypot(r + 1, p.Z) - 2));
            var secondError = Math.Min(Math.Abs(double.Hypot(r - .5, p.Z - .6) - 2), Math.Abs(double.Hypot(r + .5, p.Z - .6) - 2));
            await Close(firstError, 0, 1e-10);
            await Close(secondError, 0, 1e-10);
        }
        await CheckLifts(hit);
    }

    /// <summary>Verifies that the collapsed latitude of a common horn or spindle can survive separated sweeps.</summary>
    [Test]
    [Arguments(2d, 1)]
    [Arguments(1d, 2)]
    public async Task Should_retain_poles_on_disjoint_sweeps(double major, int count)
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, major, 2, 0);
        var hit = SurfaceIntersections.IntersectCoaxialTori(torus, new(0, 0, 1, Math.Tau), torus, new(2, 0, 3, Math.Tau));
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        await Assert.That(hit.Points.Length).IsEqualTo(count);
        foreach (var sample in hit.Points.ToArray())
        {
            await Close(Radius(sample.Point), 0, 1e-12);
            await Close(Math.Abs(sample.Point.Z), Math.Sqrt(4 - major * major), 1e-12);
        }
        await CheckLifts(hit);
    }

    private static async Task CheckLifts(RadialSurfaceIntersection hit)
    {
        foreach (var sample in hit.Points.ToArray())
        {
            await Close(hit.FirstSurface.Spline.Evaluate(sample.FirstParameters.X, sample.FirstParameters.Y).OffsetFrom(sample.Point).Length, 0, 1e-9);
            await Close(hit.SecondSurface.Spline.Evaluate(sample.SecondParameters.X, sample.SecondParameters.Y).OffsetFrom(sample.Point).Length, 0, 1e-9);
        }
        foreach (var arc in hit.Curves.ToArray())
        {
            await Assert.That(arc.Curve.Degree).IsEqualTo(2);
            await Assert.That(arc.LiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
            for (var i = 0; i <= 24; i++)
            {
                var t = new ParameterInterval(arc.Curve.DomainStart, arc.Curve.DomainEnd).Evaluate(i / 24d);
                var a = arc.FirstParameters.Evaluate(t);
                var b = arc.SecondParameters.Evaluate(t);
                var point = arc.Curve.Evaluate(t);
                await Assert.That(hit.FirstSurface.ModeledDomain.Contains(new(a.X, a.Y), 1e-12)).IsTrue();
                await Assert.That(hit.SecondSurface.ModeledDomain.Contains(new(b.X, b.Y), 1e-12)).IsTrue();
                await Close(hit.FirstSurface.Spline.Evaluate(a.X, a.Y).OffsetFrom(point).Length, 0, arc.LiftDeviationBound + 1e-12);
                await Close(hit.SecondSurface.Spline.Evaluate(b.X, b.Y).OffsetFrom(point).Length, 0, arc.LiftDeviationBound + 1e-12);
            }
        }
    }

    private static double Radius(Point3d point) => double.Hypot(point.X, point.Y);
    private static double Degrees(double value) => value * (Math.PI / 180);

    private static Frame3d Frame(Point3d origin, Vector3d axis, Vector3d seam) =>
        Frame3d.TryCreateFromStep(origin, axis, seam, out var frame) ? frame : throw new InvalidOperationException("Invalid test frame.");

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
