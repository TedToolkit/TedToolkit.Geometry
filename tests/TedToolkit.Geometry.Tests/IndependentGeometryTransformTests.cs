using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class IndependentGeometryTransformTests
{
    private static readonly Point3d Origin = new(1, -2, 3);
    private static readonly Point3d Pivot = new(5, -1, 2);
    private static readonly Frame3d Turn = Frame3d.Identity.Rotate(new(0, 0, 1), Math.PI / 2).Translate(new(3, -2, 1));
    private static readonly Vector3d SignedScale = new(-2, 3, .5);
    private static readonly Vector3d UniformScale = new(2, 2, 2);

    [Test]
    public async Task Should_transform_independent_rational_curve_with_signed_pivot_scale()
    {
        var native = await ReadReference();
        var original = new BSplineCurve(2, [new(1, 2, 3), new(2, 3, -1), new(4, 1, 2)], [2, 2, 2, 6, 6, 6], [1, .5, 1.5]);
        var moved = (BSplineCurve)CurveConverter.ToKernel(CurveOperations.Transform(CurveConverter.ToRecord(original), Turn, SignedScale, Pivot));
        await Assert.That(moved.Knots.SequenceEqual(original.Knots)).IsTrue();
        await Assert.That(moved.Weights.SequenceEqual(original.Weights)).IsTrue();
        await CheckCurve(moved, native["rational-curve"], [2, 3, 5, 6]);
        await Assert.That(original.Evaluate(2)).IsEqualTo(new Point3d(1, 2, 3));
    }

    [Test]
    public async Task Should_scale_a_line_then_apply_the_placement()
    {
        var native = await ReadReference();
        var line = new LineSegment3d(Origin, new(2, 1, 4));
        var moved = CurveConverter.ToKernel(CurveOperations.Transform(CurveConverter.ToRecord(line), Turn, SignedScale));
        await Assert.That(moved is LineSegment3d).IsTrue();
        await CheckCurve(moved, native["signed-line"], [0, .25, .75, 1]);
    }

    [Test]
    public async Task Should_preserve_the_ellipse_and_its_parameter_phase_under_positive_uniform_scale()
    {
        var native = await ReadReference();
        var ellipse = new Ellipse3d(Frame3d.Identity.Translate(new(1, -2, 3)), 3, 1.5);
        var frame = Frame3d.Identity.Rotate(Pivot, new(0, 0, 2), Math.PI / 2).Translate(new(-1, 2, .5));
        var moved = (Ellipse3d)CurveConverter.ToKernel(CurveOperations.Transform(CurveConverter.ToRecord(ellipse), frame, UniformScale));
        await Assert.That(moved.XRadius).IsEqualTo(6);
        await Assert.That(moved.YRadius).IsEqualTo(3);
        double[] angles = [0, 25, 100, 300];
        for (var i = 0; i < angles.Length; i++)
            await CheckVector(moved.Evaluate(ToRadians(angles[i])).OffsetFrom(default), native["ellipse"], 3 * i);

        await Assert.That(native["curve-refusals"].SequenceEqual([1d, 1d, 1d])).IsTrue();
        await Assert.That(() => GeometryTransforms.TransformCurve(ellipse, Turn, new(2, 1, 2))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => GeometryTransforms.TransformCurve(ellipse, Turn, new(-2, -2, -2))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Transform3d.CreateAxisRotation(Pivot, default, Math.PI / 2)).Throws<ArgumentException>();
        await Assert.That(ellipse.Evaluate(0)).IsEqualTo(new Point3d(4, -2, 3));
    }

    [Test]
    public async Task Should_transform_independent_rational_surface_without_changing_uv()
    {
        var native = await ReadReference();
        var original = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 3, 2), new(4, 0, 1), new(4, 3, 5)],
            [1, 1, 3, 3], [2, 2, 5, 5], [1, 2, .5, 1.5]);
        var moved = (BSplineSurface)SurfaceConverter.ToKernel(SurfaceOperations.Transform(SurfaceConverter.ToRecord(original), Turn, SignedScale, Pivot));
        await Assert.That(moved.KnotsU.SequenceEqual(original.KnotsU) && moved.KnotsV.SequenceEqual(original.KnotsV)).IsTrue();
        await Assert.That(moved.Weights.SequenceEqual(original.Weights)).IsTrue();
        await CheckSurface(moved, native["rational-surface"], [(1.25, 2.5), (2.1, 3.75), (2.9, 4.9)]);
        await Assert.That(original.Evaluate(1, 2)).IsEqualTo(default(Point3d));
    }

    [Test]
    [Arguments("plane")]
    [Arguments("sphere")]
    [Arguments("cylinder")]
    [Arguments("cone")]
    public async Task Should_preserve_analytic_surface_coordinates_at_uniform_scale(string key)
    {
        var native = await ReadReference();
        var frame = Frame3d.Identity.Translate(new(1, -2, 3));
        (ISurface3d Surface, (double U, double V)[] Stations) source = key switch
        {
            "plane" => (new PlanarSurface3d(Origin, new(1, 0, 0), new(0, 1, 0)), [(0.25, 0.5), (1.1, 1.75), (2.9, 4.9)]),
            "sphere" => (new SphereSurface3d(frame, 1.5), [(ToRadians(25), ToRadians(5)), (ToRadians(100), ToRadians(25)), (ToRadians(300), ToRadians(55))]),
            "cylinder" => (new CylinderSurface3d(frame, 1.5), [(ToRadians(25), 1), (ToRadians(100), 2.5), (ToRadians(300), 6)]),
            "cone" => (new ConeSurface3d(frame, 1.5, Math.Atan(.5)), [(ToRadians(25), 1), (ToRadians(100), 2.5), (ToRadians(300), 6)]),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var moved = SurfaceConverter.ToKernel(SurfaceOperations.Transform(SurfaceConverter.ToRecord(source.Surface), Turn, UniformScale));
        await Assert.That(moved.GetType()).IsEqualTo(source.Surface.GetType());
        await CheckSurface(moved, native[key], source.Stations);
    }

    [Test]
    public async Task Should_refuse_degenerate_scales_and_traces_with_no_standalone_edit()
    {
        var native = await ReadReference();
        var plane = new PlanarSurface3d(Origin, new(1, 0, 0), new(0, 1, 0));
        var record = SurfaceConverter.ToRecord(plane);
        await Assert.That(native["surface-refusals"].SequenceEqual([1d, 1d])).IsTrue();
        await Assert.That(() => SurfaceOperations.Transform(record, Turn, new(2, 1, 2))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceOperations.Transform(record, Turn, new(1, 0, 1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(plane.Evaluate(0, 0)).IsEqualTo(Origin);

        var support = plane.CreatePatch(new(0, 0, 1, 1));
        var trace = new CurveOnSurface(support, new BSplineCurve(1, [default, new(1, 1, 0)], [0, 0, 1, 1]));
        await Assert.That(() => GeometryTransforms.TransformCurve(trace, Turn)).Throws<NotSupportedException>();
        await Assert.That(() => GeometryTransforms.TransformCurve(new LineSegment3d(default, new(1, 0, 0)), Turn,
            new(1, 1e-12, 1))).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task CheckCurve(ICurve3d curve, double[] native, double[] stations)
    {
        for (var i = 0; i < stations.Length; i++)
        {
            var jet = curve.EvaluateJet(stations[i], SplineKnotSide.Right);
            await CheckVector(jet.Position.OffsetFrom(default), native, 6 * i);
            await CheckVector(jet.FirstDerivative, native, 6 * i + 3);
        }
    }

    private static async Task CheckSurface(ISurface3d surface, double[] native, (double U, double V)[] stations)
    {
        for (var i = 0; i < stations.Length; i++)
        {
            var (point, du, dv) = surface.EvaluateWithDerivatives(stations[i].U, stations[i].V);
            await CheckVector(point.OffsetFrom(default), native, 9 * i);
            await CheckVector(du, native, 9 * i + 3);
            await CheckVector(dv, native, 9 * i + 6);
        }
    }

    private static async Task CheckVector(Vector3d actual, double[] native, int index) =>
        await Assert.That(actual.Subtract(new(native[index], native[index + 1], native[index + 2])).Length).IsLessThanOrEqualTo(2e-10);

    private static double ToRadians(double degrees) => degrees * (Math.PI / 180);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() => SolidCoreReference.ReadObservations(
        "independent_geometry_transforms", "TEDTOOLKIT_INDEPENDENT_GEOMETRY_TRANSFORMS_REFERENCE");
}
