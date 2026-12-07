using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlaceInWidestGapTests
{
    /// <summary>Compares the uncovered angular ranges, placed frame, and invariant surface points with pinned SolidCore.</summary>
    [Test]
    [Arguments("cylinder-half")]
    [Arguments("cylinder-placed")]
    [Arguments("cylinder-band")]
    [Arguments("cylinder-through")]
    [Arguments("cylinder-oblique")]
    [Arguments("cylinder-spline")]
    [Arguments("cone-apex")]
    [Arguments("sphere-cap")]
    [Arguments("sphere-through")]
    [Arguments("sphere-untrimmed")]
    [Arguments("sphere-lune")]
    [Arguments("torus-half")]
    [Arguments("torus-tube-gap")]
    [Arguments("torus-tube-through")]
    [Arguments("revolution-line")]
    [Arguments("revolution-arc")]
    public async Task Should_match_the_pinned_seam_placement(string scenario)
    {
        var (surface, loops, point) = ReadFixture(scenario);
        var placed = SurfaceOperations.PlaceSeamInWidestGap(SurfaceConverter.ToRecord(surface), loops, seamPoint: point);
        var record = (await CurvatureSampleReference.Read())[$"surface-place-seam-{scenario}"];
        await CheckSeam(placed.Sweep, record[0..3]);
        await Assert.That(placed.Tube.HasValue).IsEqualTo(record[3] != 0);
        if (placed.Tube is { } tube)
            await CheckSeam(tube, record[4..7]);

        var actual = SurfaceConverter.ToKernel(placed.Surface);
        var frame = actual switch
        {
            CylinderSurface3d cylinder => cylinder.Frame,
            ConeSurface3d cone => cone.Frame,
            SphereSurface3d sphere => sphere.Frame,
            TorusSurface3d torus => torus.Frame,
            PlacedRevolutionSurface3d revolution => Frame(default, revolution.Placement.XAxis, revolution.Placement.YAxis),
            _ => throw new InvalidOperationException("The analytic kind was lost through Record."),
        };
        Vector3d[] axes = [frame.XAxis, frame.YAxis, frame.ZAxis];
        for (var i = 0; i < axes.Length; i++)
        {
            var at = 7 + i * 3;
            var native = new Vector3d(record[at], record[at + 1], record[at + 2]);
            await Assert.That(axes[i].Subtract(native).Length).IsLessThanOrEqualTo(1e-11);
        }
        foreach (var angle in new[] { .1, .7, 2.4, 4.1, 5.9 })
            foreach (var meridian in new[] { .1, .5, .9 })
            {
                var expected = surface.Evaluate(angle + (placed.Sweep.Angle ?? 0), meridian);
                await Assert.That(actual.Evaluate(angle, meridian).OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-11);
            }
    }

    /// <summary>Compares placement through an explicit seam point on the revolution of an unbounded line.</summary>
    [Test]
    public async Task Should_match_the_native_unbounded_revolution()
    {
        var profile = new Line3d(new(2, 0, 0), new(1, 0, 2));
        var surface = new PlacedRevolutionSurface3d(profile, default, new(0, 0, 1), Transform3d.Identity);
        var placed = SurfaceSeams.PlaceInWidestGap(surface, [[AtAngle(Level(2, 0), 0, 360)], [AtAngle(Level(3, 2), 0, 360, true)]],
            seamPoint: new(0, 2, 0));
        var native = (await CurvatureSampleReference.Read())["surface-place-seam-revolution-unbounded"];
        await CheckSeam(placed.Sweep, native[0..3]);
        await Assert.That(placed.Tube.HasValue).IsFalse();
        var origin = placed.Surface.Evaluate(0, 0);
        await Assert.That(origin.OffsetFrom(new(2 * native[7], 2 * native[8], 2 * native[9])).Length).IsLessThanOrEqualTo(1e-11);
        foreach (var parameter in new[] { -3d, -.5, 0, 1, 4 })
            await Assert.That(placed.Surface.Evaluate(.2, parameter).OffsetFrom(surface.Evaluate(.2 + native[0], parameter)).Length)
                .IsLessThanOrEqualTo(1e-11);
    }

    /// <summary>Checks the analytic arc generator uses the same seam as its rational spline representation.</summary>
    [Test]
    public async Task Should_place_a_seam_on_an_analytic_arc_revolution()
    {
        var (_, loops, _) = ReadFixture("revolution-arc");
        var arc = new CircularArc3d(new(Frame(new(3, 0, 0), new(1, 0, 0), new(0, 0, 1)), 1), -Math.PI / 2, Math.PI / 2);
        var surface = new PlacedRevolutionSurface3d(arc, default, new(0, 0, 1), Transform3d.Identity);
        var placed = SurfaceSeams.PlaceInWidestGap(surface, loops);
        var native = (await CurvatureSampleReference.Read())["surface-place-seam-revolution-arc"];
        await CheckSeam(placed.Sweep, native[0..3]);
        await Assert.That(placed.Surface.Evaluate(0, .5).OffsetFrom(surface.Evaluate(native[0], .5)).Length).IsLessThanOrEqualTo(1e-11);
    }

    /// <summary>Checks tube seam angles are measured from the geometric outer equator and preserve the authored tube phase.</summary>
    [Test]
    public async Task Should_preserve_the_authored_torus_tube_phase()
    {
        var (_, loops, _) = ReadFixture("torus-tube-gap");
        var input = new TorusSurface3d(Frame3d.Identity, 3, 1, .37);
        var placed = SurfaceSeams.PlaceInWidestGap(input, loops);
        var native = (await CurvatureSampleReference.Read())["surface-place-seam-torus-tube-gap"];
        await CheckSeam(placed.Tube!.Value, native[4..7]);
        await Assert.That(placed.Sweep.Angle.HasValue).IsFalse();
        await Assert.That(((TorusSurface3d)placed.Surface).TubeStartRadians).IsEqualTo(.37);
    }

    /// <summary>Checks an angular extremum inside a short rational knot span survives both chart projections and loop directions.</summary>
    [Test]
    [Arguments("cylinder-narrow", false)]
    [Arguments("cylinder-narrow", true)]
    [Arguments("torus-narrow", false)]
    [Arguments("torus-narrow", true)]
    public async Task Should_find_angular_extrema_between_regular_samples(string scenario, bool reversed)
    {
        var references = await CurvatureSampleReference.Read();
        var source = references[$"surface-seam-model-{scenario}"];
        var count = (int)source[1];
        var points = new Point3d[count];
        var weights = new double[count];
        for (var i = 0; i < count; i++)
        {
            var at = 2 + 4 * i;
            points[i] = new(source[at], source[at + 1], source[at + 2]);
            weights[i] = source[at + 3];
        }
        var knots = source[(2 + 4 * count)..];
        if (reversed)
        {
            // Keep the same Bézier pieces and concentrate the angular excursion around a regular sample.
            for (var i = 0; i < knots.Length; i++)
                knots[i] = knots[i] switch { .50031 => .4999999, .50051 => .5000002, _ => knots[i] };
        }
        var spline = new BSplineCurve((int)source[0], points, knots, weights);
        ICurve3d curve = reversed ? spline.ToHomogeneousCurve() : spline;
        var basis = 2 * Math.Atan(.25);
        var degrees = basis * 180 / Math.PI;
        ISurface3d surface;
        SurfaceBoundaryEdge[] loop;
        if (scenario == "cylinder-narrow")
        {
            surface = new CylinderSurface3d(Frame3d.Identity, 2);
            loop = [AtAngle(Level(2, 0), 0, degrees), new(curve, new(0, 1)), AtAngle(Level(2, 1), 0, degrees, true),
                Segment(new(2, 0, 1), new(2, 0, 0))];
        }
        else
        {
            surface = new TorusSurface3d(Frame3d.Identity, 3, 1);
            var radial = new Vector3d(Math.Cos(basis), Math.Sin(basis), 0);
            var far = new Circle3d(Frame(new(3 * radial.X, 3 * radial.Y, 0), radial, new(0, 0, 1)), 1);
            var near = new Circle3d(Frame(new(3, 0, 0), new(1, 0, 0), new(0, 0, 1)), 1);
            loop = [AtAngle(Level(4, 0), 0, degrees), AtAngle(far, 0, degrees), new(curve, new(0, 1), true),
                AtAngle(near, 0, degrees, true)];
        }
        if (reversed)
            loop = loop.Reverse().Select(edge => edge with { IsReversed = !edge.IsReversed }).ToArray();

        var placement = SurfaceSeams.PlaceInWidestGap(surface, [loop]);
        var referenceScenario = scenario == "torus-narrow" ? "torus-narrow-split" : scenario;
        var native = references[$"surface-place-seam-{referenceScenario}"];
        await CheckSeam(placement.Sweep, native[0..3]);
        if (placement.Tube is { } tube)
            await CheckSeam(tube, native[4..7]);
        var coveredEnd = (placement.Tube ?? placement.Sweep).Gap!.Value.Min;
        await Assert.That(coveredEnd).IsEqualTo(2 * Math.Atan(.65)).Within(1e-11);
    }

    /// <summary>Checks finite arguments, support kinds, and the singular fallback directions of a full-turn boundary.</summary>
    [Test]
    public async Task Should_reject_invalid_seam_arguments()
    {
        var (cylinder, band, _) = ReadFixture("cylinder-band");
        await Assert.That(() => SurfaceSeams.PlaceInWidestGap(cylinder, band, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceSeams.PlaceInWidestGap(cylinder, band, -1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceSeams.PlaceInWidestGap(cylinder, band, seamPoint: new(double.PositiveInfinity, 0, 0)))
            .Throws<ArgumentException>();
        await Assert.That(() => SurfaceSeams.PlaceInWidestGap(cylinder, band, seamPoint: new(0, 0, 1))).Throws<ArgumentException>();
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        await Assert.That(() => SurfaceSeams.PlaceInWidestGap(plane, [])).Throws<NotSupportedException>();
        var native = (await CurvatureSampleReference.Read())["surface-place-seam-refusals"];
        await Assert.That(native.SequenceEqual(new[] { 1d, 1d })).IsTrue();
        var radiusTwo = new CylinderSurface3d(Frame3d.Identity, 2);
        await Assert.That(() => SurfaceSeams.PlaceInWidestGap(radiusTwo, [])).Throws<ArgumentException>();
        await Assert.That(() => SurfaceSeams.PlaceInWidestGap(radiusTwo,
            [[AtAngle(Level(2, 0), 0, 180), Segment(new(-2, 0, 0), new(2, 0, 0))]])).Throws<ArgumentException>();
        var torus = new TorusSurface3d(Frame3d.Identity, 3, 1);
        await Assert.That(() => SurfaceSeams.PlaceInWidestGap(torus, [], seamPoint: new(3, 0, 0))).Throws<ArgumentException>();
        var skew = new PlacedRevolutionSurface3d(new LineSegment3d(new(2, 0, 0), new(0, 2, 0)), default, new(0, 0, 1), Transform3d.Identity);
        await Assert.That(() => SurfaceSeams.PlaceInWidestGap(skew, [])).Throws<NotSupportedException>();
    }

    private static async Task CheckSeam(ClosedSurfaceSeam seam, double[] expected)
    {
        await Assert.That(seam.Angle.HasValue).IsEqualTo(expected[0] >= 0);
        await Assert.That(seam.Gap.HasValue).IsEqualTo(expected[1] >= 0);
        if (seam.Angle is { } angle)
            await Assert.That(angle).IsEqualTo(expected[0]).Within(1e-11);
        if (seam.Gap is { } gap)
        {
            await Assert.That(gap.Min).IsEqualTo(expected[1]).Within(1e-11);
            await Assert.That(gap.Length).IsEqualTo(expected[2]).Within(1e-11);
        }
    }

    private static (ISurface3d Surface, SurfaceBoundaryEdge[][] Loops, Point3d? Seam) ReadFixture(string scenario)
    {
        var identity = Frame3d.Identity;
        if (scenario.StartsWith("cylinder", StringComparison.Ordinal))
        {
            if (scenario is "cylinder-half" or "cylinder-placed")
            {
                var frame = scenario == "cylinder-half" ? identity : Frame(new(1, 2, 3), new(.6, .8, 0), new(0, 0, 1));
                var bottom = new Circle3d(frame, 2);
                var top = new Circle3d(frame.Translate(frame.ZAxis.Scale(3)), 2);
                return (new CylinderSurface3d(frame, 2),
                    [[AtAngle(bottom, 0, 90), AtAngle(bottom, 90, 180), Segment(frame.ToWorld(new Point3d(-2, 0, 0)), frame.ToWorld(new Point3d(-2, 0, 3))),
                        AtAngle(top, 90, 180, true), AtAngle(top, 0, 90, true), Segment(frame.ToWorld(new Point3d(2, 0, 3)), frame.ToWorld(new Point3d(2, 0, 0)))]], null);
            }
            if (scenario is "cylinder-band" or "cylinder-through")
                return (new CylinderSurface3d(identity, 5), [[AtAngle(Level(5, 0), 0, 360)], [AtAngle(Level(5, 3), 0, 360, true)]],
                    scenario == "cylinder-through" ? new Point3d(3, 4, 1) : null);
            if (scenario == "cylinder-oblique")
            {
                var top = new Ellipse3d(Frame(default, new(1, 0, 1), new(0, 1, 0)), Math.Sqrt(2), 1);
                return (new CylinderSurface3d(identity, 1), [[AtAngle(Level(1, -2), -90, 90), Segment(new(0, 1, -2), new(0, 1, 0)),
                    AtAngle(top, -90, 90, true), Segment(new(0, -1, 0), new(0, -1, -2))]], null);
            }
            var quarter = new BSplineCurve(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
            return (new CylinderSurface3d(identity, 1), [[new(quarter, new(0, 1)), Segment(new(0, 1, 0), new(0, 1, 1)),
                AtAngle(Level(1, 1), 0, 90, true), Segment(new(1, 0, 1), new(1, 0, 0))]], null);
        }
        if (scenario == "cone-apex")
        {
            var apex = new Point3d(0, 0, -Math.Sqrt(3));
            return (new ConeSurface3d(identity, 1, Math.PI / 6), [[Segment(apex, new(-1, 0, 0)),
                AtAngle(Level(1, 0), 90, 180, true), Segment(new(0, 1, 0), apex)]], null);
        }
        if (scenario.StartsWith("sphere", StringComparison.Ordinal))
        {
            var sphere = new SphereSurface3d(identity, 2);
            if (scenario == "sphere-untrimmed")
                return (sphere, [], null);
            if (scenario == "sphere-lune")
            {
                var at0 = new Circle3d(Frame(default, new(1, 0, 0), new(0, 0, 1)), 2);
                var at90 = new Circle3d(Frame(default, new(0, 1, 0), new(0, 0, 1)), 2);
                return (sphere, [[AtAngle(at90, -90, 0), AtAngle(at90, 0, 90), AtAngle(at0, 0, 90, true), AtAngle(at0, -90, 0, true)]], null);
            }
            var height = Math.Sqrt(3);
            return (sphere, [[AtAngle(Level(1, height), 0, 360)]], scenario == "sphere-through" ? new Point3d(0, 1, height) : null);
        }
        if (scenario.StartsWith("torus", StringComparison.Ordinal))
        {
            var torus = new TorusSurface3d(identity, 3, 1);
            var tube0 = new Circle3d(Frame(new(3, 0, 0), new(1, 0, 0), new(0, 0, 1)), 1);
            if (scenario == "torus-half")
            {
                var tube180 = new Circle3d(Frame(new(-3, 0, 0), new(-1, 0, 0), new(0, 0, 1)), 1);
                return (torus, [[AtAngle(Level(4, 0), 0, 180), AtAngle(tube180, 0, 360), AtAngle(Level(4, 0), 0, 180, true), AtAngle(tube0, 0, 360, true)]], null);
            }
            if (scenario == "torus-tube-through")
            {
                var tube90 = new Circle3d(Frame(new(0, 3, 0), new(0, 1, 0), new(0, 0, 1)), 1);
                var top = Level(3, 1);
                return (torus, [[AtAngle(top, 0, 90), AtAngle(tube90, -270, 90), AtAngle(top, 0, 90, true), AtAngle(tube0, -270, 90, true)]], new(3, 0, 1));
            }
            var radius = 3 + Math.Sqrt(3) / 2;
            return (torus, [[AtAngle(Level(radius, -.5), 0, 360)], [AtAngle(Level(radius, .5), 0, 360, true)]], null);
        }

        if (scenario == "revolution-arc")
        {
            var meridian = new Circle3d(Frame(new(3, 0, 0), new(1, 0, 0), new(0, 0, 1)), 1);
            var along90 = new Circle3d(Frame(new(0, 3, 0), new(0, 1, 0), new(0, 0, 1)), 1);
            var curve = new CircularArc3d(meridian, -Math.PI / 2, Math.PI / 2).ToBSplineCurve();
            return (new PlacedRevolutionSurface3d(curve, default, new(0, 0, 1), Transform3d.Identity),
                [[AtAngle(Level(3, -1), 0, 90), AtAngle(along90, -90, 90), AtAngle(Level(3, 1), 0, 90, true),
                    AtAngle(meridian, -90, 90, true)]], null);
        }
        var profile = new LineSegment3d(new(2, 0, 0), new(3, 0, 2));
        return (new PlacedRevolutionSurface3d(profile, default, new(0, 0, 1), Transform3d.Identity),
            [[AtAngle(Level(2, 0), 0, 180), Segment(new(-2, 0, 0), new(-3, 0, 2)), AtAngle(Level(3, 2), 0, 180, true), new(profile, new(0, 1), true)]], null);
    }

    private static Frame3d Frame(Point3d origin, Vector3d x, Vector3d y) => Frame3d.TryCreate(origin, x, y, out var frame)
        ? frame : throw new InvalidOperationException("A fixture frame is singular.");

    private static SurfaceBoundaryEdge AtAngle(ICurve3d curve, double start, double end, bool reversed = false) =>
        new(curve, new(start * Math.PI / 180, end * Math.PI / 180), reversed);

    private static Circle3d Level(double radius, double z) => new(Frame3d.Identity.Translate(new(0, 0, z)), radius);

    private static SurfaceBoundaryEdge Segment(Point3d a, Point3d b) => new(new LineSegment3d(a, b), new(0, 1));
}
