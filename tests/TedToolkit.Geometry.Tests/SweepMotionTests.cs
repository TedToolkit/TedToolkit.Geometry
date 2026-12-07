namespace TedToolkit.Geometry.Tests;

internal sealed class SweepMotionTests
{
    private const string Fixture = "sweep_motion";
    private const string Reference = "TEDTOOLKIT_SWEEP_MOTION_REFERENCE";
    private static readonly Point3d Point = new(2, -3, 4);
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("linear-tie-x", 1.0, -1.0, 3.0)]
    [Arguments("linear-tie-y", -5.0, 1.0, -1.0)]
    [Arguments("linear-oblique", 12.0, 5.0, 3.0)]
    [Arguments("linear-short", 0.0, 0.0, 4e-13)]
    [Arguments("linear-zero", 0.0, 0.0, 0.0)]
    public async Task Should_match_translation_frames_and_axis_priority(string name, double x, double y, double z)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var displacement = new Vector3d(x, y, z);
        var ok = SweepPathQueries.TryGetTranslationMotion(Point, displacement, out var motion);
        await Assert.That(ok).IsEqualTo(native[0] == 1);
        await CheckTransform(Transform3d.CreateTranslation(displacement), native, ok ? 25 : 1);
        if (!ok)
            return;
        await CheckFrame(motion.Start, native, 1);
        await CheckFrame(motion.End, native, 13);
        await CheckTransform(motion.Transform, native, 25);
    }

    [Test]
    [Arguments("rotation-oblique", 70.0)]
    [Arguments("rotation-negative", -120.0)]
    [Arguments("rotation-full", 360.0)]
    [Arguments("rotation-near-full", 360.0 - 5e-13)]
    [Arguments("rotation-on-axis", 90.0)]
    [Arguments("rotation-scaled-axis-zone", 90.0)]
    public async Task Should_match_rotation_frames_and_independent_transform(string name, double degrees)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var (point, axis) = name switch
        {
            "rotation-oblique" => (Point, new Line3d(new(1.5, 2, -5), new(1, 2, 3))),
            "rotation-on-axis" => (new Point3d(0, 0, 12), new Line3d(default, Z)),
            "rotation-scaled-axis-zone" => (new Point3d(.001, 0, 1e10), new Line3d(default, Z)),
            _ => (Point, new Line3d(new(1, 2, 0), Z)),
        };
        var radians = double.DegreesToRadians(degrees);
        var ok = SweepPathQueries.TryGetRotationMotion(point, axis, radians, out var motion);
        await Assert.That(ok).IsEqualTo(native[0] == 1);
        await CheckTransform(SweepPathQueries.GetRotationSweepTransform(axis, radians), native, ok ? 25 : 1);
        if (!ok)
            return;
        await CheckFrame(motion.Start, native, 1);
        await CheckFrame(motion.End, native, 13);
        await CheckTransform(motion.Transform, native, 25);
        if (name is "rotation-full" or "rotation-near-full")
            await Assert.That(motion.Transform).IsEqualTo(Transform3d.Identity);
    }

    [Test]
    [Arguments("closure-open", 59.0, 6)]
    [Arguments("closure-closed", -60.0, 6)]
    [Arguments("closure-slightly-short", 120.0 - 2e-13, 3)]
    [Arguments("closure-slightly-long", 180.0 + 2e-13, 2)]
    [Arguments("closure-over", 180.1, 2)]
    [Arguments("closure-zero", 360.0, 0)]
    public async Task Should_match_the_repeated_revolution_limit(string name, double degrees, int count)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name].Single();
        var radians = double.DegreesToRadians(degrees);
        if (native < 0)
        {
            Action compare = () => SweepPathQueries.IsRotationSweepClosed(radians, count);
            await Assert.That(compare).Throws<ArgumentOutOfRangeException>();
        }
        else
            await Assert.That(SweepPathQueries.IsRotationSweepClosed(radians, count)).IsEqualTo(native == 1);
    }

    [Test]
    [Arguments("axis-crosses")]
    [Arguments("axis-boundary")]
    [Arguments("axis-outside")]
    [Arguments("axis-curved-sliver")]
    [Arguments("axis-tangent")]
    [Arguments("axis-transverse")]
    [Arguments("axis-in-hole")]
    [Arguments("axis-through-hole-and-material")]
    public async Task Should_match_axis_interval_classification_against_exact_trims(string name)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name].Single();
        var oblique = new Vector3d(Math.Cos(.137), Math.Sin(.137), 0);
        var (middle, direction) = name switch
        {
            "axis-crosses" => (new Point3d(0, 1, 0), X),
            "axis-outside" => (new Point3d(0, -1, 0), X),
            "axis-curved-sliver" => (default(Point3d).Along(Z.Cross(oblique), 1.9999), oblique),
            "axis-tangent" => (new Point3d(0, 2, 0), X),
            "axis-transverse" => (default(Point3d), Z),
            _ => (default(Point3d), X),
        };
        ICurve3d[] profile = name switch
        {
            "axis-curved-sliver" or "axis-tangent" or "axis-transverse" => [new Circle3d(Frame3d.Identity, 2)],
            "axis-in-hole" or "axis-through-hole-and-material" => [new Circle3d(Frame3d.Identity, 2), new Circle3d(Frame3d.Identity, 1)],
            _ => Rectangle(),
        };
        var sheet = BrepPrimitives.CreatePlanarFaces(profile);
        var span = name == "axis-in-hole" ? .5 : 5;
        var segment = new LineSegment3d(middle.Along(direction, -span), middle.Along(direction, span));
        await Assert.That(sheet.FaceHasInteriorAlongSegment(new(0), segment, sheet.Tolerance)).IsEqualTo(native == 1);

        if (name is "axis-crosses" or "axis-curved-sliver")
        {
            var curves = Array.ConvertAll(profile, curve => BrepPrimitives.ReadSweepSpline(curve, sheet.Tolerance, nameof(profile)));
            Action generate = () => BrepPrimitives.CreateRotationalSweep(curves, middle, direction, 35, capEnds: true);
            await Assert.That(generate).Throws<ArgumentException>().WithMessageMatching("*rotation axis crosses the profile interior*");
        }
    }

    private static ICurve3d[] Rectangle()
    {
        Point3d[] points = [new(-2, 0, 0), new(2, 0, 0), new(2, 3, 0), new(-2, 3, 0)];
        return [.. points.Select((point, i) => new LineSegment3d(point, points[(i + 1) % points.Length]))];
    }

    private static Task CheckFrame(Frame3d frame, double[] native, int index) =>
        CheckAxes(frame.Origin, frame.XAxis, frame.YAxis, frame.ZAxis, native, index);

    private static Task CheckTransform(Transform3d transform, double[] native, int index) =>
        CheckAxes(transform.Origin, transform.XAxis, transform.YAxis, transform.ZAxis, native, index);

    private static async Task CheckAxes(Point3d origin, Vector3d x, Vector3d y, Vector3d z, double[] native, int index)
    {
        await Assert.That(origin.OffsetFrom(new(native[index], native[index + 1], native[index + 2])).Length).IsLessThan(1e-12);
        await Assert.That(x.Subtract(new(native[index + 3], native[index + 4], native[index + 5])).Length).IsLessThan(1e-12);
        await Assert.That(y.Subtract(new(native[index + 6], native[index + 7], native[index + 8])).Length).IsLessThan(1e-12);
        await Assert.That(z.Subtract(new(native[index + 9], native[index + 10], native[index + 11])).Length).IsLessThan(1e-12);
    }
}
