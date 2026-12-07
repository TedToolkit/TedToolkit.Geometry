using static TedToolkit.Geometry.Tests.SurfaceIntersectionsTests.TorusPairAssertions;

namespace TedToolkit.Geometry.Tests.SurfaceIntersectionCurve3dTests;

internal sealed class SplinePlaneIntersectionTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Bounds2d Large = new(-1, -1, 4, 4);

    [Test]
    [Arguments("saddle")]
    [Arguments("interior-loop")]
    [Arguments("clipped-loop")]
    [Arguments("tangent")]
    [Arguments("rational")]
    [Arguments("overlap")]
    public async Task Should_cover_the_native_sections_and_keep_both_lifts(string fixture)
    {
        var surface = fixture switch
        {
            "saddle" => Saddle(.5, .5),
            "rational" => Bowl(.5, .5, true),
            "overlap" => Tensor(1, (_, _) => 0),
            _ => Bowl(.5, .5),
        };
        var height = fixture switch
        {
            "saddle" => .0625,
            "rational" => .12,
            "interior-loop" or "clipped-loop" => .09,
            _ => 0,
        };
        var plane = Horizontal(height);
        var rectangle = fixture == "clipped-loop" ? new Bounds2d(0, -1, .5, 2) : Large;
        var hit = SurfaceIntersections.IntersectSplinePlane(surface, Unit, plane, rectangle);
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"spline-plane-{fixture}";
        var counts = native[key];
        var curves = hit.Curves.ToArray();
        if (fixture == "overlap")
        {
            await Assert.That(hit.CoincidentSurfaceCells.ToArray().Single()).IsEqualTo(Unit);
            await Assert.That(curves.All(piece => piece.IsCoincidentBoundary)).IsTrue();
            await Close(curves.Sum(piece => piece.Curve.GetArcLength()), 4, 1e-8);
        }
        else
        {
            await Assert.That(curves.Length).IsEqualTo((int)counts[0]);
            await Assert.That(hit.CoincidentSurfaceCells.Length).IsEqualTo(0);
            await Assert.That(curves.Any(piece => piece.IsCoincidentBoundary)).IsFalse();
        }
        await Assert.That(hit.Points.Length).IsEqualTo((int)counts[1]);
        for (var i = 0; i < counts[0] + counts[1]; i++)
        {
            var values = native[$"{key}-{i}"];
            if (values[0] == 2)
            {
                var point = hit.Points.ToArray().Single();
                await Close(point.Point.OffsetFrom(ReadPoint(values, 1)).Length, 0, 2e-7);
                await CheckContact(point, surface, plane);
                continue;
            }
            for (var j = 1; j < values.Length; j += 3)
            {
                var point = ReadPoint(values, j);
                var nearest = curves.Min(piece => piece.Curve.SolvePoint(point, new(SingleResult: true)).Single().Distance);
                await Close(nearest, 0, 4e-6);
            }
        }
        foreach (var piece in curves)
            await CheckLifts(piece, surface, plane, rectangle);
        if (fixture is "interior-loop" or "clipped-loop")
        {
            var piece = curves.Single();
            await Close(piece.Curve.GetArcLength(relativeTolerance: 1e-9),
                .3 * (fixture == "interior-loop" ? Math.Tau : Math.PI), 4e-6);
        }
    }

    [Test]
    public async Task Should_keep_an_off_center_stationary_contact()
    {
        var surface = Bowl(.13, .73);
        var plane = Horizontal(0);
        var hit = SurfaceIntersections.IntersectSplinePlane(surface, Unit, plane, Large);
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        var contact = hit.Points.ToArray().Single();
        await Close(contact.Point.OffsetFrom(new(.13, .73, 0)).Length, 0, 1e-9);
        await CheckContact(contact, surface, plane);
        var otherChart = new Bounds2d(.2, 0, 1, 1);
        var outside = SurfaceIntersections.IntersectSplinePlane(surface, otherChart, plane, Large);
        await Assert.That(outside.Points.Length + outside.Curves.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_retain_both_crossing_saddle_lines()
    {
        var surface = Saddle(.31, .67);
        var plane = Horizontal(0);
        var hit = SurfaceIntersections.IntersectSplinePlane(surface, Unit, plane, Large);
        var curves = hit.Curves.ToArray();
        await Close(curves.Sum(piece => piece.Curve.GetArcLength(relativeTolerance: 1e-9)), 2, 2e-6);
        foreach (var piece in curves)
        {
            await CheckLifts(piece, surface, plane, Large);
            var t = piece.Curve.DomainStart + .5 * (piece.Curve.DomainEnd - piece.Curve.DomainStart);
            var point = piece.Curve.Evaluate(t);
            await Close(Math.Min(Math.Abs(point.X - .31), Math.Abs(point.Y - .67)), 0, 1e-6);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_trace_a_repeated_root_along_the_tangent_ridge(bool diagonal)
    {
        var intercept = diagonal ? .25 : .371;
        var slope = diagonal ? .5 : 0;
        var surface = Tensor(2, (i, j) =>
        {
            var (u, v) = (i * .5, j * .5);
            var u2 = i == 2 ? 1 : 0;
            var v2 = j == 2 ? 1 : 0;
            return v2 - 2 * (intercept + slope * u) * v + intercept * intercept +
                   2 * intercept * slope * u + slope * slope * u2;
        });
        var plane = Horizontal(0);
        var result = SurfaceIntersections.IntersectSplinePlane(surface, Unit, plane, Large);
        var curve = result.Curves.ToArray().Single();
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Close(curve.Curve.GetArcLength(relativeTolerance: 1e-9), double.Hypot(1, slope), 1e-7);
        var middle = curve.Curve.Evaluate(curve.Curve.DomainStart + (curve.Curve.DomainEnd - curve.Curve.DomainStart) / 2);
        await Close(middle.Y, intercept + slope * middle.X, 1e-9);
        await CheckLifts(curve, surface, plane, Large);
    }

    /// <summary>Replays the WR-75 quartic tangent circle and verifies the closed trace against its unit-radius geometry.</summary>
    [Test]
    public async Task Should_trace_the_wr75_tangent_circle()
    {
        var surface = Wr75TangentCircle.Quartic();
        var plane = Horizontal(0);
        var rectangle = new Bounds2d(-3, -3, 3, 3);
        var hit = SurfaceIntersections.IntersectSplinePlane(surface, Unit, plane, rectangle);
        var curve = hit.Curves.ToArray().Single();
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(hit.CoincidentSurfaceCells.Length).IsEqualTo(0);
        await Assert.That(curve.IsCoincidentBoundary).IsFalse();
        await Close(curve.Curve.ControlPoints[0].OffsetFrom(curve.Curve.ControlPoints[^1]).Length, 0, 1e-10);
        await Close(curve.Curve.GetArcLength(relativeTolerance: 1e-9), Math.Tau, 3e-6);
        for (var i = 0; i < 36; i++)
        {
            var angle = i * Math.Tau / 36;
            await Close(SpatialGap(curve.Curve, new(Math.Cos(angle), Math.Sin(angle), 0)), 0, Tolerance);
        }

        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        const string key = "spline-plane-wr75-quartic";
        await Assert.That(native[key]).IsEquivalentTo(new[] { 1d, 1d });
        var witness = native[$"{key}-0"];
        await Assert.That(witness[0]).IsEqualTo(1d);
        for (var j = 1; j < witness.Length; j += 3)
            await Close(SpatialGap(curve.Curve, ReadPoint(witness, j)), 0, 4e-6);
        await CheckLifts(curve, surface, plane, rectangle);
    }

    /// <summary>Retains the quadrant of a rational tangent circle selected by the affine plane window.</summary>
    [Test]
    public async Task Should_clip_a_tangent_circle_with_a_positive_weight_denominator()
    {
        var surface = Wr75TangentCircle.Quartic(rational: true);
        var plane = Horizontal(0);
        var rectangle = new Bounds2d(0, 0, 3, 3);
        var hit = SurfaceIntersections.IntersectSplinePlane(surface, Unit, plane, rectangle);
        var curve = hit.Curves.ToArray().Single();
        await Assert.That(hit.Points.Length + hit.CoincidentSurfaceCells.Length).IsEqualTo(0);
        await Close(curve.Curve.GetArcLength(relativeTolerance: 1e-9), Math.PI / 2, 2e-6);
        for (var i = 0; i <= 12; i++)
        {
            var angle = i * Math.PI / 24;
            await Close(SpatialGap(curve.Curve, new(Math.Cos(angle), Math.Sin(angle), 0)), 0, Tolerance);
        }
        await CheckLifts(curve, surface, plane, rectangle);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_clip_a_coplanar_region_on_both_rectangles(bool windowInside)
    {
        var surface = Tensor(1, (_, _) => 0);
        var plane = Horizontal(0);
        var rectangle = windowInside ? new Bounds2d(.2, .2, .8, .8) : new Bounds2d(-.2, -.2, .8, .8);
        var expected = windowInside ? rectangle : new Bounds2d(0, 0, .8, .8);
        var result = SurfaceIntersections.IntersectSplinePlane(surface, Unit, plane, rectangle);
        var curves = result.Curves.ToArray();
        await Assert.That(result.CoincidentSurfaceCells.ToArray().Single()).IsEqualTo(Unit);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Close(curves.Sum(piece => piece.Curve.GetArcLength()), 2 * (expected.Width + expected.Height), 1e-8);
        foreach (var piece in curves)
        {
            await Assert.That(piece.IsCoincidentBoundary).IsTrue();
            await CheckLifts(piece, surface, plane, expected);
        }
    }

    [Test]
    public async Task Should_omit_shared_edges_between_continuous_coplanar_knot_cells()
    {
        Point3d[] points = [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 0), new(1, 1, 0)];
        var surface = new BSplineSurface(1, 1, points, [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var plane = Horizontal(0);
        var hit = SurfaceIntersections.IntersectSplinePlane(surface, Unit, plane, Large);
        await Assert.That(hit.CoincidentSurfaceCells.Length).IsEqualTo(2);
        var curve = hit.Curves.ToArray().Single();
        await Close(curve.Curve.GetArcLength(), 4, 1e-8);
        await CheckLifts(curve, surface, plane, Large);
    }

    [Test]
    public async Task Should_join_sections_across_a_knot_with_a_tangent_break()
    {
        Point3d[] points =
        [
            new(0, 0, -.4), new(0, 1, .6), new(.5, 0, -.4), new(.5, 1, .6),
            new(1, 0, -.7), new(1, 1, .3),
        ];
        var surface = new BSplineSurface(1, 1, points, [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var plane = Horizontal(0);
        var result = SurfaceIntersections.IntersectSplinePlane(surface, Unit, plane, Large);
        var curve = result.Curves.ToArray().Single();
        var corner = curve.Curve.SolvePoint(new(.5, .4, 0), new(SingleResult: true)).Single();
        await Close(corner.Distance, 0, 1e-9);
        await Close(curve.Curve.GetArcLength(relativeTolerance: 1e-9), .5 + double.Hypot(.5, .3), 1e-8);
        await CheckLifts(curve, surface, plane, Large);
    }

    private static PlanarSurface3d Horizontal(double height) => new(new(0, 0, height), new(1, 0, 0), new(0, 1, 0));
    private static BSplineSurface Saddle(double u, double v) => Tensor(1, (i, j) => (i - u) * (j - v));

    private static BSplineSurface Bowl(double u, double v, bool rational = false)
    {
        double[] first = [u * u, u * (u - 1), (u - 1) * (u - 1)];
        double[] second = [v * v, v * (v - 1), (v - 1) * (v - 1)];
        return Tensor(2, (i, j) => first[i] + second[j], rational);
    }

    private static BSplineSurface Tensor(int degree, Func<int, int, double> height, bool rational = false)
    {
        var control = new List<Point3d>();
        var weights = new List<double>();
        for (var i = 0; i <= degree; i++)
            for (var j = 0; j <= degree; j++)
            {
                control.Add(new(i / (double)degree, j / (double)degree, height(i, j)));
                if (rational)
                    weights.Add(i == 1 && j == 1 ? .75 : i == j ? 1.15 : 1);
            }
        var knots = new double[2 * (degree + 1)];
        knots.AsSpan(degree + 1).Fill(1);
        return new(degree, degree, control.ToArray(), knots, knots, weights.ToArray());
    }

    private static async Task CheckLifts(SplinePlaneIntersectionCurve piece, BSplineSurface surface, PlanarSurface3d plane,
        Bounds2d rectangle)
    {
        var interval = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
        await Assert.That(new ParameterInterval(piece.SurfaceParameters.DomainStart, piece.SurfaceParameters.DomainEnd)).IsEqualTo(interval);
        await Assert.That(new ParameterInterval(piece.PlaneParameters.DomainStart, piece.PlaneParameters.DomainEnd)).IsEqualTo(interval);
        await Assert.That(piece.SurfaceLiftDeviationBound + piece.PlaneLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        for (var i = 0; i <= 160; i++)
        {
            var t = interval.Evaluate(i / 160d);
            var a = piece.SurfaceParameters.Evaluate(t);
            var b = piece.PlaneParameters.Evaluate(t);
            var uv = Unit.Clamp(new Point2d(a.X, a.Y));
            var planeUv = rectangle.Clamp(new Point2d(b.X, b.Y));
            await Close(double.Hypot(a.X - uv.X, a.Y - uv.Y), 0, 1e-10);
            await Close(double.Hypot(b.X - planeUv.X, b.Y - planeUv.Y), 0, 1e-10);
            var p = piece.Curve.Evaluate(t);
            var onSurface = surface.Evaluate(uv.X, uv.Y);
            await Close(p.OffsetFrom(onSurface).Length, 0, piece.SurfaceLiftDeviationBound + 1e-10);
            await Close(p.OffsetFrom(plane.Evaluate(planeUv.X, planeUv.Y)).Length, 0, piece.PlaneLiftDeviationBound + 1e-10);
        }
    }

    private static async Task CheckContact(SurfaceIntersectionSample sample, BSplineSurface surface, PlanarSurface3d plane)
    {
        await Close(sample.Point.OffsetFrom(surface.Evaluate(sample.FirstParameters.X, sample.FirstParameters.Y)).Length, 0, Tolerance);
        await Close(sample.Point.OffsetFrom(plane.Evaluate(sample.SecondParameters.X, sample.SecondParameters.Y)).Length, 0, Tolerance);
    }

    private static Point3d ReadPoint(double[] values, int index) => new(values[index], values[index + 1], values[index + 2]);

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
