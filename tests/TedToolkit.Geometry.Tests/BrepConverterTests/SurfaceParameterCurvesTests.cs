using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class SurfaceParameterCurvesTests
{
    private const double Tolerance = 1e-8;
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly ParameterInterval Unit = new(0, 1);
    private static readonly double[] Fractions = [0, .125, .375, .625, .875, 1];

    [Test]
    public async Task Should_recover_planar_polynomial_and_rational_curves_on_their_active_intervals()
    {
        var rust = await ReadRust();
        var plane = PlanarSurface3d.FromPoints(new(1, 2, 3), new(3, 2, 3), new(1, 2, 7));
        await Check("plane-line", plane, new(new Line3d(new(2, 2, 4), new(3, 0, 7)), new(-1, 3), true), rust);
        var polyline = new Polyline3d([new(1, 2, 3), new(3, 2, 3), new(3, 2, 7), new(5, 2, 9)]);
        await Check("plane-polyline", plane, new(polyline, new(.5, 3)), rust);
        var cubic = new BSplineCurve(3, [new(1, 2, 3), new(4, 2, 3), new(2, 2, 6), new(5, 2, 8)], [0, 0, 0, 0, 2, 2, 2, 2]);
        await Check("plane-cubic", plane, new(cubic, new(.5, 1.5)), rust);
        var rational = new BSplineCurve(2, [new(3, 2, 3), new(3, 2, 5), new(1, 2, 5)], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
        await Check("plane-rational", plane, new(rational, new(.125, .875)), rust);

        const double a = .013209624271103393;
        const double b = 1.2985843833752286;
        var rounded = new BSplineCurve(2, [default, new(1, 2, 0), new(3, 1, 0)], [a, a, a, b, b, b]);
        await Check("rounded-end", new PlanarSurface3d(default, X, Y), new(rounded, new(a, b)), rust);
    }

    [Test]
    public async Task Should_keep_circle_and_ruling_parameters_on_the_original_analytic_surfaces()
    {
        var rust = await ReadRust();
        var cylinder = new CylinderSurface3d(default, 2);
        await Check("cylinder-parallel", cylinder, new(Circle(new(0, 0, .75), Y, X, 2), new(.3, 3.2), true), rust);
        await Check("cylinder-ruling", cylinder, new(new LineSegment3d(new(2, 0, 2), new(2, 0, -2)), new(.2, .8)), rust);
        await Check("cone-ruling", new ConeSurface3d(default, 2, Math.PI / 4),
            new(new LineSegment3d(new(0, 0, -2), new(4, 0, 2)), Unit), rust);
        var meridian = new ParameterInterval(-Math.PI / 2, Math.PI / 2);
        var meridionalArc = new CircularArc3d(Circle(default, Y, Z, 5), meridian.Min, meridian.Max);
        await Check("sphere-meridian", new SphereSurface3d(default, 5), new(meridionalArc, meridian), rust);

        var torus = new TorusSurface3d(default, 5, 1, .2);
        var tube = new ParameterInterval(.3, .3 + Math.Tau);
        await Check("torus-meridian", torus,
            new(new CircularArc3d(Circle(new(5, 0, 0), X, Z, 1), tube.Min, tube.Max), tube), rust);
        await Check("torus-parallel", torus, new(new Circle3d(Frame(default, X, Y).Translate(Z), 5), new(.5, 3)), rust);
    }

    [Test]
    public async Task Should_invert_affine_spline_boundaries_including_both_directions_of_a_closed_rim()
    {
        var rust = await ReadRust();
        double[] knots = [0, 0, 1, 1];
        var patch = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], knots, knots);
        await Check("spline-diagonal", patch, new(new LineSegment3d(new(.25, 0, 0), new(.75, 1, 0)), Unit),
            rust);

        var band = SurfaceSplineForm.Create(new CylinderFaceLabel(default, 2), new(0, -2, Math.Tau, 2), Tolerance);
        var (rim, forward) = ConicSplineForm.Create(Circle(new(0, 0, -2), X, Y, 2), 0, Math.Tau);
        await Check("closed-rim", band.Spline, new(rim, forward), rust, periodU: 4);
        var (reverse, backward) = ConicSplineForm.Create(Circle(new(0, 0, -2), X, new(0, -1, 0), 2), 0, Math.Tau);
        await Check("closed-rim-reversed", band.Spline, new(reverse, backward, true), rust, periodU: 4);
    }

    [Test]
    public async Task Should_refuse_nonexact_lifts_and_keep_the_out_parameter_empty()
    {
        var rust = await ReadRust();
        var floor = new PlanarSurface3d(default, X, Y);
        await Check("off-plane", floor, new(new LineSegment3d(default, new(1, 1, .001)), Unit), rust);
        await Check("plane-circle", floor, new(new Circle3d(default, 2), Unit), rust);
        await Check("oblique-cylinder", new CylinderSurface3d(default, 2),
            new(new LineSegment3d(new(2, 0, 0), new(0, 2, 1)), Unit), rust);
        Action invalid = () => SurfaceParameterCurves.TryRecoverExact(floor,
            new(new CircularArc3d(new Circle3d(default, 2), 0, 1), new(0, 100)), out _);
        await Assert.That(invalid).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_project_a_zero_weight_control_as_a_direction()
    {
        var origin = new Point3d(2, 3, 4);
        var plane = new PlanarSurface3d(origin, X, Y);
        HomogeneousPoint3d[] controls = [new(new(2, 3, 4), 1), new(new(2, 5, 0), 0), new(new(4, 2, 4), 1)];
        var edge = new HomogeneousBSplineCurve(2, controls, [0, 0, 0, 1, 1, 1]);
        if (!SurfaceParameterCurves.TryRecoverExact(plane, new(edge, Unit), out var curve))
            throw new InvalidOperationException("The planar homogeneous curve has an exact lift.");
        var rational = (HomogeneousBSplineCurve2d)curve;
        await Assert.That(rational.ControlPoints[1]).IsEqualTo(new HomogeneousPoint2d(new(2, 5), 0));
        for (var i = 0; i <= 32; i++)
        {
            var uv = rational.Evaluate(i / 32d);
            await GeometryAssert.Close(Distance(edge.Evaluate(i / 32d), plane.Evaluate(uv.X, uv.Y)), 0,
                "zero-weight lift");
        }
    }

    private static async Task Check(string name, ISurface3d surface, SurfaceBoundaryEdge edge,
        IReadOnlyDictionary<string, double[]> rust, Bounds2d? faceDomain = null, double periodU = 0)
    {
        var expected = rust[name];
        var found = SurfaceParameterCurves.TryRecoverExact(surface, edge, out var curve, Tolerance, faceDomain);
        await Assert.That(found).IsEqualTo(expected[0] != 0).Because(name);
        if (curve is null)
        {
            await Assert.That(expected[0]).IsEqualTo(0d).Because(name);
            return;
        }
        await Assert.That(curve is HomogeneousBSplineCurve2d ? 2d : 1d).IsEqualTo(expected[0]).Because(name);
        var decoded = UvCurveConverter.ToKernel(UvCurveConverter.ToRecord(curve));
        await Assert.That(decoded.DomainStart).IsEqualTo(expected[1]).Because(name);
        await Assert.That(decoded.DomainEnd).IsEqualTo(expected[2]).Because(name);

        for (var i = 0; i < Fractions.Length; i++)
        {
            var t = edge.Interval.Evaluate(Fractions[i]);
            var side = i == Fractions.Length - 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var (uv, slope) = decoded.EvaluateWithDerivative(t, side);
            var k = 3 + 4 * i;
            var offsetU = uv.X - expected[k];
            if (periodU > 0)
                offsetU = Math.IEEERemainder(offsetU, periodU);
            await Assert.That(Math.Abs(offsetU)).IsLessThan(2e-9).Because(name + " Rust U");
            await Assert.That(Math.Abs(uv.Y - expected[k + 1])).IsLessThan(2e-9).Because(name + " Rust V");
            await Assert.That(Math.Abs(slope.X - expected[k + 2])).IsLessThan(2e-9).Because(name + " Rust U derivative");
            await Assert.That(Math.Abs(slope.Y - expected[k + 3])).IsLessThan(2e-9).Because(name + " Rust V derivative");
        }

        for (var i = 0; i <= 64; i++)
        {
            var t = edge.Interval.Evaluate(i / 64d);
            var side = i == 64 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var uv = decoded.Evaluate(t, side);
            var u = periodU > 0 ? (uv.X % periodU + periodU) % periodU : uv.X;
            await Assert.That(Distance(edge.Curve.Evaluate(t, side), surface.Evaluate(u, uv.Y)))
                .IsLessThan(Tolerance / 2).Because(name + " spatial lift");
        }
    }

    private static Frame3d Frame(Point3d origin, Vector3d x, Vector3d y) =>
        Frame3d.TryCreate(origin, x, y, out var frame) ? frame : throw new InvalidOperationException("Invalid test frame.");

    private static Circle3d Circle(Point3d origin, Vector3d x, Vector3d y, double radius) => new(Frame(origin, x, y), radius);

    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("pcurve_recovery", "TEDTOOLKIT_PCURVE_RECOVERY_SOLIDCORE_REFERENCE");
}
