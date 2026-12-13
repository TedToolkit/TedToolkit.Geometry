using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class FittedParameterCurveTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly ParameterInterval Unit = new(0, 1);

    [Test]
    [Arguments(2.002, true)]
    [Arguments(2.006, false)]
    public async Task Should_reject_only_the_conic_that_is_provably_clear_of_the_support_band(double radius, bool expected)
    {
        const double tolerance = .005;
        var cylinder = new CylinderSurface3d(default, 2);
        var edge = new SurfaceBoundaryEdge(new Circle3d(default, radius), new(0, 1.5));
        var fits = SurfaceParameterCurves.TryFit(cylinder, edge, out var curve, tolerance);
        await Assert.That(fits).IsEqualTo(expected);
        if (expected)
            await AssertLift(cylinder, edge, curve!, tolerance);
        else
            await Assert.That(curve).IsNull();
    }

    [Test]
    public async Task Should_fit_the_inclined_cylinder_intersection_across_the_angular_seam()
    {
        const double tolerance = 1e-7;
        var rust = (await ReadRust())["inclined-cylinder"];
        var cylinder = new CylinderSurface3d(default, 2);
        var root = Math.Sqrt(5);
        if (!Frame3d.TryCreate(new(0, 0, 1), new(2 / root, 0, 1 / root), Y, out var frame))
            throw new InvalidOperationException("The ellipse needs an orthogonal frame.");
        var ellipse = new Ellipse3d(frame, root, 2);
        var edge = new SurfaceBoundaryEdge(ellipse, new(2.8, 3.6), true);
        await Assert.That(SurfaceParameterCurves.TryRecoverExact(cylinder, edge, out _, tolerance)).IsFalse();
        var uv = Fit(cylinder, edge, tolerance);
        await Assert.That(uv.DomainStart).IsEqualTo(2.8);
        await Assert.That(uv.DomainEnd).IsEqualTo(3.6);
        await Assert.That(uv.Evaluate(edge.Interval.Max).X - uv.Evaluate(edge.Interval.Min).X).IsEqualTo(.8).Within(1e-9);
        for (var i = 0; i < rust.Length / 3; i++)
        {
            var p = uv.Evaluate(rust[3 * i]);
            await Assert.That(Math.Abs(Math.IEEERemainder(p.X - rust[3 * i + 1], Math.Tau))).IsLessThan(tolerance);
            await Assert.That(Math.Abs(p.Y - rust[3 * i + 2])).IsLessThan(tolerance);
        }
        await AssertLift(cylinder, edge, uv, tolerance);
    }

    [Test]
    public async Task Should_fit_a_nonlinear_trace_on_cartesian_and_homogeneous_spline_supports()
    {
        var native = (await ReadRust())["patch-guide"];
        Point3d[] points = [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, .25)];
        double[] knots = [0, 0, 1, 1];
        var spline = new BSplineSurface(1, 1, points, knots, knots);
        var homogeneous = new HomogeneousBSplineSurface(1, 1,
            points.Select(p => HomogeneousPoint3d.FromCartesian(p, -2)).ToArray(), knots, knots);
        var range = new ParameterInterval(-.75, 2.25);
        var guide = new BSplineCurve(2, [new(.1, .3, 0), new(.5, .9, 0), new(.9, .3, 0)],
            [range.Min, range.Min, range.Min, range.Max, range.Max, range.Max]);
        var edge = new SurfaceBoundaryEdge(new CurveOnSurface(spline, guide), range);
        const double tolerance = 2e-7;
        var box = new Bounds2d(0, 0, 1, 1);
        foreach (var surface in new ISurface3d[] { spline, homogeneous })
        {
            await Assert.That(SurfaceParameterCurves.TryRecoverExact(surface, edge, out _, tolerance, box)).IsFalse();
            var curve = Fit(surface, edge, tolerance, box);
            await Assert.That(curve.DomainStart).IsEqualTo(range.Min);
            await Assert.That(curve.DomainEnd).IsEqualTo(range.Max);
            for (var i = 0; i < native.Length; i += 3)
                await Assert.That(Distance(curve.Evaluate(native[i]), new(native[i + 1], native[i + 2]))).IsLessThan(tolerance);
            await AssertLift(surface, edge, curve, tolerance);
        }
    }

    [Test]
    public async Task Should_keep_the_preimage_in_the_requested_half_of_a_folded_spline()
    {
        var rust = await ReadRust();
        Point3d[] points = [new(1, 0, 0), new(1, 1, .25), new(-1, 0, 0), new(-1, 1, -.25),
            new(1, 0, 0), new(1, 1, .25)];
        var surface = new BSplineSurface(2, 1, points, [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var guide = new BSplineCurve(2, [new(.7, .3, 0), new(.8, .7, 0), new(.9, .3, 0)], [0, 0, 0, 1, 1, 1]);
        var edge = new SurfaceBoundaryEdge(new CurveOnSurface(surface, guide), Unit);
        const double tolerance = 2e-7;
        foreach (var (name, box) in new[]
        {
            ("folded-left", new Bounds2d(0, 0, .499, 1)),
            ("folded-right", new Bounds2d(.501, 0, 1, 1)),
        })
        {
            var expected = rust[name];
            var fit = Fit(surface, edge, tolerance, box);
            for (var i = 0; i < expected.Length; i += 3)
            {
                var uv = fit.Evaluate(expected[i]);
                await Assert.That(box.Contains(uv)).IsTrue();
                await Assert.That(Distance(uv, new(expected[i + 1], expected[i + 2]))).IsLessThan(tolerance);
            }
            await AssertLift(surface, edge, fit, tolerance);
        }
    }

    [Test]
    public async Task Should_use_the_interior_direction_to_fit_a_general_circle_from_a_sphere_pole()
    {
        var native = (await ReadRust())["pole-incidence"];
        var sphere = new SphereSurface3d(default, 1);
        const double tolerance = 1e-7;
        var s = Math.Sqrt(.5);
        if (!Frame3d.TryCreate(new(.5, 0, .5), new(-s, 0, s), Y, out var frame))
            throw new InvalidOperationException("The oblique circle needs a valid frame.");
        var edge = new SurfaceBoundaryEdge(new Circle3d(frame, s), new(0, 1.8));
        await Assert.That(SurfaceParameterCurves.TryRecoverExact(sphere, edge, out _, tolerance)).IsFalse();
        var fit = Fit(sphere, edge, tolerance);
        for (var i = 0; i < native.Length; i += 3)
        {
            var uv = fit.Evaluate(native[i]);
            await Assert.That(Distance(sphere.Evaluate(uv.X, uv.Y), sphere.Evaluate(native[i + 1], native[i + 2])))
                .IsLessThanOrEqualTo(tolerance);
        }
        await AssertLift(sphere, edge, fit, tolerance);
    }

    [Test]
    public async Task Should_clip_the_skew_edge_at_the_supported_quarter_line()
    {
        const double tolerance = 2e-3;
        const double radius = .2;
        const double height = 5;
        const double epsilon = .0095;
        var native = (await ReadRust())["quarter-fit"];
        var form = SurfaceSplineForm.Create(new CylinderFaceLabel(default, radius),
            new(0, 0, 100 * Math.PI / 180, height), tolerance);
        var (sine, cosine) = Math.SinCos(epsilon);
        var line = new LineSegment3d(new(.2006 * cosine, -.2006 * sine, 0), new(.2006 * cosine, .2006 * sine, height));
        var edge = new SurfaceBoundaryEdge(line, Unit);
        // Current SolidCore STEP assembly resolves these cylinder trims before the fallback provider.
        // The explicit C# fitter below must still reproduce the resulting skew trim's UV endpoints.
        await Assert.That(native[0]).IsEqualTo(0d);
        await Assert.That(native[1]).IsEqualTo(0d);
        await Assert.That(SurfaceParameterCurves.TryRecoverExact(form.Spline, edge, out _, tolerance, form.ModeledDomain)).IsFalse();
        var fitted = Fit(form.Spline, edge, tolerance, form.ModeledDomain);
        var start = fitted.Evaluate(0);
        var end = fitted.Evaluate(1);
        await GeometryAssert.Close(start.X, native[3] - native[2], "Rust clipped U");
        await GeometryAssert.Close(start.Y, native[4], "Rust start V");
        await Assert.That(Math.Abs(end.X - (native[5] - native[2]))).IsLessThan(1e-8);
        await GeometryAssert.Close(end.Y, native[6], "Rust end V");
        await AssertLift(form.Spline, edge, fitted, tolerance);
        await Assert.That(SurfaceParameterCurves.TryFit(form.Spline, edge, out var rejected, 1e-4, form.ModeledDomain)).IsFalse();
        await Assert.That(rejected).IsNull();
    }

    [Test]
    public async Task Should_build_a_portable_loop_from_fitted_exact_and_authored_trims()
    {
        const double a = .3;
        const double b = 1.35;
        const double tolerance = 1e-7;
        var plane = new PlanarSurface3d(default, X, Y);
        var outer = new Circle3d(default, 2);
        var inner = new Circle3d(default, 1);
        Point3d[] joints = [outer.Evaluate(a), outer.Evaluate(b), inner.Evaluate(b), inner.Evaluate(a)];
        EdgeRecord[] edges =
        [
            new(new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 2), a, b, 0, 1, false, null),
            new(new SegmentRecord(At(joints[1]), At(joints[2])), 0, 1, 1, 2, false, null),
            new(new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 1), a, b, 3, 2, false, null),
            new(new SegmentRecord(At(joints[0]), At(joints[3])), 0, 1, 0, 3, false, null),
        ];
        var authored = new SplineCurve2dRecord(1, [new(joints[1].X, joints[1].Y), new(joints[2].X, joints[2].Y)], [0, 0, 1, 1]);
        ParameterLoopUse[] uses = [new(0), new(1, AuthoredCurve: authored), new(2, true), new(3, true)];
        var box = new Bounds2d(-2, -2, 2, 2);
        await Assert.That(BrepConverter.TryRecoverExactParameterLoop(plane, edges, uses, out _, tolerance, box)).IsFalse();
        if (!BrepConverter.TryRecoverFittedParameterLoop(plane, edges, uses, out var loop, tolerance, box))
            throw new InvalidOperationException("The circular sector needs fitted UV arcs.");
        var saved = (SplineCurve2dRecord)loop.Trims[1].ParameterCurve;
        await Assert.That(saved.Controls.SequenceEqual(authored.Controls)).IsTrue();
        await Assert.That(saved.Knots.SequenceEqual(authored.Knots)).IsTrue();
        await Assert.That(((SplineCurve2dRecord)loop.Trims[3].ParameterCurve).Degree).IsEqualTo(1);
        await Assert.That(loop.Trims[2].IsReversed).IsTrue();
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [.. joints.Select(p => new VertexRecord(At(p), null))], [.. edges], [loop],
            [FaceRecord.FromPlane(new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)), new(-2, -2, 2, 2), [0])],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Assert.That(body.GetSurfaceArea(relativeTolerance: 1e-10)).IsEqualTo(1.5 * (b - a)).Within(1e-6);
        var mesh = BrepTessellator.TessellateAll(record, 64);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(10);
        await Assert.That(mesh.Vertices.All(point => point.Z == 0)).IsTrue();

        static Coordinate3 At(Point3d point) => new(point.X, point.Y, point.Z);
    }

    private static ICurve2d Fit(ISurface3d surface, SurfaceBoundaryEdge edge, double tolerance, Bounds2d? bounds = null)
    {
        if (!SurfaceParameterCurves.TryFit(surface, edge, out var curve, tolerance, bounds))
            throw new InvalidOperationException($"Cannot fit the trim on {surface.GetType().Name}.");
        return UvCurveConverter.ToKernel(UvCurveConverter.ToRecord(curve));
    }

    private static async Task AssertLift(ISurface3d surface, SurfaceBoundaryEdge edge, ICurve2d curve, double tolerance)
    {
        for (var i = 0; i <= 256; i++)
        {
            var t = edge.Interval.Evaluate(i / 256d);
            var side = i == 256 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var uv = curve.Evaluate(t, side);
            await Assert.That(Distance(surface.Evaluate(uv.X, uv.Y), edge.Curve.Evaluate(t, side))).IsLessThanOrEqualTo(tolerance);
        }
    }

    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
    private static double Distance(Point2d a, Point2d b) => double.Hypot(a.X - b.X, a.Y - b.Y);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("fitted_trims", "TEDTOOLKIT_FITTED_TRIMS_SOLIDCORE_REFERENCE");
}
