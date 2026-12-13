namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class SurfaceBoundaryExtentTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly ParameterInterval Turn = new(0, Math.Tau);
    private static readonly ParameterInterval Meridian = new(-Math.PI / 2, Math.PI / 2);
    private static readonly ParameterInterval Unit = new(0, 1);

    [Test]
    public async Task Should_attach_the_hole_to_the_same_cylinder_turn_and_align_the_measured_chart()
    {
        var rust = await ReadRust();
        const double seam = -10 * Math.PI / 180;
        var (s, c) = Math.SinCos(seam);
        var bottom = Circle(default, new(c, s, 0), new(-s, c, 0), 20);
        var top = Circle(new(0, 0, 60), new(c, s, 0), new(-s, c, 0), 20);
        var side = new LineSegment3d(bottom.Evaluate(0), top.Evaluate(0));
        const double a = 15 * Math.PI / 180;
        const double b = 25 * Math.PI / 180;
        Point3d At(double u, double height) => new(20 * Math.Cos(u), 20 * Math.Sin(u), height);
        var hole = new BSplineCurve(1, [At(a, 25), At(b, 25), At(b, 35), At(a, 35), At(a, 25)],
            [0, 0, 1, 2, 3, 4, 4]);
        SurfaceBoundaryEdge[] outer = [new(bottom, Turn), new(side, Unit), new(top, Turn, true), new(side, Unit, true)];
        var label = new CylinderFaceLabel(default, 20);
        await Assert.That(SurfaceChartAlignment.TryMeasureChart(label, [outer, [new(hole, new(0, 4))]], 1e-9, out var chart)).IsTrue();
        await AssertExtent(chart.Domain, rust["hole"], Math.Tau, 0, "cylinder with hole");
        await GeometryAssert.Close(chart.Domain.Width, Math.Tau, "one turn even with an inner loop");
        var liftedHole = OnTurn(a, chart.Domain.Min.X, Math.Tau);
        await Assert.That(liftedHole).IsGreaterThan(chart.Domain.Min.X);
        await Assert.That(liftedHole + b - a).IsLessThan(chart.Domain.Max.X);

        var aligned = SurfaceChartAlignment.Align([chart], [], 1e-9)[0];
        var form = SurfaceSplineForm.Create(aligned.Label, aligned.Domain, 1e-9);
        await Assert.That(form.Spline.DomainU).IsEqualTo((0d, 4d));
        var point = form.Spline.Evaluate(form.ModeledDomain.Min.X, form.ModeledDomain.Min.Y);
        await GeometryAssert.Close(Distance(point, bottom.Evaluate(0)), 0, "measured seam survives chart generation");
    }

    [Test]
    public async Task Should_restore_full_hemispheres_and_bores_when_poles_hide_azimuths()
    {
        var rust = await ReadRust();
        var sphere = new SphereSurface3d(default, 15);
        var rim = Circle(default, X, Y, 15);
        var south = Circle(default, X, new(0, 0, -1), 15);
        ParameterInterval quarter = new(0, Math.PI / 2);
        SurfaceBoundaryEdge[] hemisphere =
        [
            new(rim, quarter, true), new(south, quarter), new(south, quarter, true), new(rim, new(Math.PI / 2, Math.Tau), true),
        ];
        await Check(sphere, [hemisphere], rust["hemisphere"], 1e-9, "hemisphere", Math.Tau);

        sphere = new SphereSurface3d(default, 5);
        var seam = Circle(default, X, Z, 5);
        var hole = Bore(.4, 4.8);
        SurfaceBoundaryEdge[] seamLoop = [new(seam, Meridian), new(seam, Meridian, true)];
        SurfaceBoundaryEdge[] holeLoop = [new(hole, Turn, true)];
        await Check(sphere, [seamLoop, holeLoop], rust["bore-seam-first"], 1e-9, "seam loop first", Math.Tau);
        await Check(sphere, [holeLoop, seamLoop], rust["bore-hole-first"], 1e-9, "hole loop first", Math.Tau);
        var drill = Bore(0, 4);
        ParameterInterval below = new(-Math.PI / 2, -Math.Asin(.6));
        ParameterInterval above = new(Math.Asin(.6), Math.PI / 2);
        SurfaceBoundaryEdge[] outer =
        [
            new(seam, below), new(drill, new(Math.PI, Math.Tau)), new(seam, above), new(seam, above, true),
            new(drill, new(0, Math.PI)), new(seam, below, true),
        ];
        for (var k = 0; k < outer.Length; k++)
            await Check(sphere, [[.. outer.Skip(k), .. outer.Take(k)]], rust[$"both-poles-{k}"], 1e-9, "seam return across both poles", Math.Tau);
    }

    [Test]
    public async Task Should_measure_the_same_spherical_lune_from_any_start_or_traversal_direction()
    {
        var rust = await ReadRust();
        var sphere = new SphereSurface3d(default, 10);
        (double Center, double Width)[] cases = [(0, .2), (0, .02), (Math.PI, .2), (1, .5), (-.05, .3), (6.2, .4)];
        for (var index = 0; index < cases.Length; index++)
        {
            var (center, width) = cases[index];
            var a = MeridionalCircle(center - width / 2, 10);
            var b = MeridionalCircle(center + width / 2, 10);
            ParameterInterval north = new(0, Math.PI / 2);
            ParameterInterval south = new(-Math.PI / 2, 0);
            SurfaceBoundaryEdge[][] order =
            [
                [new(a, Meridian), new(b, Meridian, true)],
                [new(b, Meridian), new(a, Meridian, true)],
                [new(a, north), new(b, Meridian, true), new(a, south)],
                [new(b, south, true), new(a, Meridian), new(b, north, true)],
            ];
            for (var j = 0; j < order.Length; j++)
            {
                var box = await Check(sphere, [order[j]], rust[$"lune-{index * 4 + j}"], 1e-9, "spherical lune", Math.Tau);
                await GeometryAssert.Close(box.Width, width, "the two meridians determine the width");
            }
        }
    }

    [Test]
    [Arguments("thin-exact", 0d, false)]
    [Arguments("just-outside-band", .0046, false)]
    [Arguments("just-inside-band", .0048, false)]
    [Arguments("thin", .2, false)]
    [Arguments("thin-opposite-side", .2, true)]
    public async Task Should_measure_a_thin_spherical_lune_on_the_native_branch_at_each_reach(string name, double reach, bool oppositeSide)
    {
        var rust = await SolidCoreReference.ReadObservations("thin_sphere_extent", "TEDTOOLKIT_THIN_SPHERE_EXTENT_SOLIDCORE_REFERENCE");
        const double radius = .05;
        var sphere = new SphereSurface3d(default, radius);
        var (first, second) = oppositeSide ? (.9, .3) : (.3, .9);
        // Compare the selected parameter representative as well as the span from the pinned extent probe.
        await Check(sphere, [[new(MeridionalCircle(first, radius), Meridian), new(MeridionalCircle(second, radius), Meridian, true)]],
            rust[name], reach, name, periodU: 0);
    }

    [Test]
    public async Task Should_refine_interior_extrema_and_distinguish_winding_from_backtracking()
    {
        var rust = await ReadRust();
        var cylinder = new CylinderSurface3d(default, 20);
        var h = Math.Sqrt(.5);
        var cut = new Ellipse3d(Frame(new(0, 0, 30), new(h, 0, h), Y), 20 * Math.Sqrt(2), 20);
        var wound = await Check(cylinder, [[new(cut, new(0, 33 * Math.Tau))]], rust["winding"], 1e-9, "33 turns", Math.Tau);
        await GeometryAssert.Close(wound.Width, 33 * Math.Tau, "wound angle");
        await Assert.That(rust["too-many-turns"][0]).IsEqualTo(0d);
        await Assert.That(SurfaceBoundaryExtent.TryMeasure(cylinder, [[new(cut, new(0, 1e6 * Math.Tau))]], 1e-9, out var refused)).IsFalse();
        await Assert.That(refused).IsEqualTo(Bounds2d.Empty);

        var bottom = Circle(default, X, Y, 20);
        var top = Circle(new(0, 0, 60), X, Y, 20);
        var down = new LineSegment3d(bottom.Evaluate(0), top.Evaluate(0));
        var cases = new[] { .01, .1, .5, 1.1 };
        for (var i = 0; i < cases.Length; i++)
        {
            var back = cases[i];
            var up = new LineSegment3d(bottom.Evaluate(back * Math.Tau), top.Evaluate(back * Math.Tau));
            SurfaceBoundaryEdge[] loop =
            [
                new(bottom, new(0, (1 + back) * Math.Tau)), new(up, Unit), new(top, new(0, back * Math.Tau), true), new(down, Unit, true),
            ];
            var measured = await Check(cylinder, [loop], rust[$"backtrack-{i}"], 1e-9, "backtracking", Math.Tau);
            await GeometryAssert.Close(measured.Width, i == 3 ? 2.1 * Math.Tau : Math.Tau, "net winding rule");
        }
    }

    [Test]
    public async Task Should_restart_projection_after_a_revolution_pole_and_recognize_a_spline_pole_within_reach()
    {
        var rust = await ReadRust();
        BSplineCurve Profile(double side) => new(2, [default, new(0, 2 * side, 0), new(1.5, 3 * side, 0)], [0, 0, 0, 1, 1, 1]);
        var east = Profile(1);
        var west = Profile(-1);
        var dome = new PlacedRevolutionSurface3d(east, default, X, default);
        var rim = Circle(new(1.5, 0, 0), Y, Z, 3);
        var half = await Check(dome, [[new(west, Unit, true), new(east, Unit), new(rim, new(Math.PI, Math.Tau), true)]],
            rust["dome"], 1e-6, "dome meridians", Math.Tau, 0, 1e-9);
        await GeometryAssert.Close(half.Width, Math.PI, "the dome goes a half turn");

        var (spline, homogeneous) = PoleSurfaces();
        var a = Circle(default, Y, Z, 15);
        var b = Circle(default, new(-1, 0, 0), Z, 15);
        var equator = Circle(default, X, Y, 15);
        ParameterInterval quarter = new(0, Math.PI / 2);
        SurfaceBoundaryEdge[] lune = [new(a, quarter, true), new(equator, new(Math.PI / 2, Math.PI)), new(b, quarter)];
        foreach (var surface in new ISurface3d[] { spline, homogeneous })
        {
            await Check(surface, [lune], rust["pole-row"], 1e-6, "approximate spline pole", 1, 0, 1e-9);
            var found = SurfaceBoundaryExtent.TryMeasure(surface, [lune], 0, out var exact);
            await Assert.That(rust["pole-row-exact"][1] < .249).IsTrue();
            await Assert.That(!found || exact.Width > .250001).IsTrue().Because("at zero reach the perturbed row contributes bounds");
        }
    }

    [Test]
    public async Task Should_unwrap_both_torus_directions_and_leave_cone_apex_angles_free()
    {
        var rust = await ReadRust();
        const double a = .4, b = 1.2, low = -.4, high = .35;
        Circle3d Ring(double v) => Circle(new(0, 0, 1.5 * Math.Sin(v)), X, Y, 5 + 1.5 * Math.Cos(v));
        Circle3d Tube(double u) => Circle(new(5 * Math.Cos(u), 5 * Math.Sin(u), 0), new(Math.Cos(u), Math.Sin(u), 0), Z, 1.5);
        var torus = new TorusSurface3d(default, 5, 1.5);
        var measured = await Check(torus,
            [[new(Ring(low), new(a, b)), new(Tube(b), new(low, high)), new(Ring(high), new(a, b), true), new(Tube(a), new(low, high), true)]],
            rust["torus"], 1e-9, "torus across its tube seam", Math.Tau, Math.Tau);
        await GeometryAssert.Close(measured.Height, high - low, "short arc across the tube seam");

        var cone = new ConeSurface3d(default, 2, -.4);
        var apex = new Point3d(0, 0, 2 / Math.Tan(.4));
        var baseCircle = Circle(default, X, Y, 2);
        var sideA = new LineSegment3d(baseCircle.Evaluate(.2), apex);
        var sideB = new LineSegment3d(baseCircle.Evaluate(1.2), apex);
        await Check(cone, [[new(baseCircle, new(.2, 1.2)), new(sideB, Unit), new(sideA, Unit, true)]], rust["cone"], 1e-9,
            "cone apex", Math.Tau);
        Func<bool> windsThroughApex = () => SurfaceBoundaryExtent.TryMeasure(cone, [[new(new ConeFlank(apex.Z), Unit)]], 1e-9, out _);
        await Assert.That(windsThroughApex).Throws<ArithmeticException>();
    }

    private sealed class ConeFlank(double height) : ICurve3d
    {
        public double DomainStart => 0;
        public double DomainEnd => 1;
        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
        {
            const double rate = 4 * Math.Tau;
            var (s, c) = Math.SinCos(rate * parameter);
            var r = 2 * parameter;
            return new(new(r * c, r * s, (1 - parameter) * height),
                new(2 * c - r * rate * s, 2 * s + r * rate * c, -height),
                new(-4 * rate * s - r * rate * rate * c, 4 * rate * c - r * rate * rate * s, 0), null);
        }
    }

    private static (BSplineSurface Spline, HomogeneousBSplineSurface Homogeneous) PoleSurfaces()
    {
        const double r = 15;
        var h = Math.Sqrt(.5);
        (double X, double Y, double Weight)[] ring =
        [
            (1, 0, 1), (1, 1, h), (0, 1, 1), (-1, 1, h), (-1, 0, 1), (-1, -1, h), (0, -1, 1), (1, -1, h), (1, 0, 1),
        ];
        (double Radius, double Height, double Weight)[] meridian = [(1, 0, 1), (1, 1, h), (0, 1, 1)];
        var points = new Point3d[27];
        var weights = new double[27];
        var homogeneous = new HomogeneousPoint3d[27];
        for (var i = 0; i < ring.Length; i++)
            for (var j = 0; j < meridian.Length; j++)
            {
                var (x, y, uWeight) = ring[i];
                var (rho, z, vWeight) = meridian[j];
                var spread = j == 2 && i % 8 != 0 ? (i % 2 == 0 ? 1 : -1) * 1e-10 * r : 0;
                var point = new Point3d(x * rho * r + spread, y * rho * r, z * r);
                var w = uWeight * vWeight;
                var k = i * meridian.Length + j;
                points[k] = point;
                weights[k] = w;
                homogeneous[k] = HomogeneousPoint3d.FromCartesian(point, w);
            }
        double[] u = [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1];
        double[] v = [0, 0, 0, 1, 1, 1];
        return (new(2, 2, points, u, v, weights), new(2, 2, homogeneous, u, v));
    }

    private static async Task<Bounds2d> Check(ISurface3d surface, IReadOnlyList<IReadOnlyList<SurfaceBoundaryEdge>> loops, double[] reference,
        double reach, string description, double periodU, double periodV = 0, double tolerance = 1e-11)
    {
        var found = SurfaceBoundaryExtent.TryMeasure(surface, loops, reach, out var extent);
        await Assert.That(found).IsEqualTo(reference[0] == 1).Because(description);
        if (found)
            await AssertExtent(extent, reference, periodU, periodV, description, tolerance);
        return extent;
    }

    private static async Task AssertExtent(Bounds2d extent, double[] reference, double periodU, double periodV, string reason, double tolerance = 1e-11)
    {
        double Offset(double x, double y, double period) => period > 0 ? Math.Round((x - y) / period) * period : 0;
        var uShift = Offset(extent.Min.X, reference[1], periodU);
        var vShift = Offset(extent.Min.Y, reference[3], periodV);
        double[] actual = [extent.Min.X - uShift, extent.Max.X - uShift, extent.Min.Y - vShift, extent.Max.Y - vShift];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(Math.Abs(actual[i] - reference[i + 1])).IsLessThanOrEqualTo(tolerance).Because($"{reason} bound {i}");
    }
    private static double OnTurn(double angle, double start, double turn) => angle + Math.Ceiling((start - angle) / turn) * turn;
    private static Circle3d Bore(double a, double d) =>
        Circle(new(d * Math.Cos(a), d * Math.Sin(a), 0), Z, new(-Math.Sin(a), Math.Cos(a), 0), Math.Sqrt(25 - d * d));
    private static Circle3d MeridionalCircle(double a, double radius) => Circle(default, new(Math.Cos(a), Math.Sin(a), 0), Z, radius);
    private static Circle3d Circle(Point3d center, Vector3d x, Vector3d y, double radius) => new(Frame(center, x, y), radius);
    private static Frame3d Frame(Point3d center, Vector3d x, Vector3d y) =>
        Frame3d.TryCreate(center, x, y, out var frame) ? frame : throw new InvalidOperationException("Invalid test frame.");
    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("surface_boundary_extent", "TEDTOOLKIT_SURFACE_BOUNDARY_EXTENT_SOLIDCORE_REFERENCE");
}
