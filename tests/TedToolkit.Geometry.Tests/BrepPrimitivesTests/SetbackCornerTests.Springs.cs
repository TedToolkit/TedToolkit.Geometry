namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("plane", false)]
    [Arguments("plane", true)]
    [Arguments("cylinder", false)]
    [Arguments("cylinder", true)]
    [Arguments("cone", false)]
    [Arguments("cone", true)]
    [Arguments("sphere", false)]
    [Arguments("sphere", true)]
    public async Task Should_construct_native_springs_and_their_tangent_plane_fields(string kind, bool relocated)
    {
        var native = await ReadFixture();
        var data = native[$"spring-{kind}-contact"];
        var movement = relocated
            ? Transform3d.Identity.Rotate(new(2, -1, 1), .81).Translate(new(-23, 35, 8))
            : Transform3d.Identity;
        var face = ReadSpringSupport(kind, movement);
        var p = movement.Transform(Vector(data, 0).AsPoint());
        var q = movement.Transform(Vector(data, 6).AsPoint());
        var tp = movement.Transform(Vector(data, 3));
        var tq = movement.Transform(Vector(data, 9));
        var spring = SetbackCorner.CreateSpring(face, p, tp, q, tq);
        await CheckHalf("p", spring.FromFirst, p, tp);
        await CheckHalf("q", spring.FromSecond, q, tq.Scale(-1));
        var (middle, first) = spring.FromFirst.Curve.EvaluateWithDerivative(1);
        var (joined, second) = spring.FromSecond.Curve.EvaluateWithDerivative(1);
        await Assert.That(middle.OffsetFrom(joined).Length).IsLessThan(1e-13);
        await Assert.That(first.Add(second).Length).IsLessThan(2e-12);

        async Task CheckHalf(string end, SetbackSpringHalf half, Point3d rail, Vector3d tangent)
        {
            await CheckNet(half.Curve, native[$"spring-{kind}-{end}-curve"], movement);
            await CheckNet(half.TangentU, native[$"spring-{kind}-{end}-u"], movement);
            await CheckNet(half.TangentV, native[$"spring-{kind}-{end}-v"], movement);
            var start = half.Curve.EvaluateWithDerivative(0);
            await Assert.That(start.Point.OffsetFrom(rail).Length).IsLessThan(2e-12);
            await Assert.That(start.Derivative.AngleTo(tangent)).IsLessThan(4e-9);
            var projected = half.ParameterCurve;
            await Assert.That(projected).IsNotNull();
            var doublesDegree = kind is "cylinder" or "cone";
            await Assert.That(projected!.Degree).IsEqualTo((doublesDegree ? 2 : 1) * half.Curve.Degree);
            for (var i = 0; i <= 32; i++)
            {
                var t = i / 32d;
                var (point, derivative) = half.Curve.EvaluateWithDerivative(t);
                var (distance, normal) = face.GetSignedDistance(point);
                await Assert.That(Math.Abs(distance)).IsLessThan(1e-12);
                var projectedU = ProjectField(half.TangentU.EvaluateHomogeneous(t), point);
                var projectedV = ProjectField(half.TangentV.EvaluateHomogeneous(t), point);
                var cross = projectedU.Cross(projectedV);
                await Assert.That(cross.TryNormalizeDirection(out var unit)).IsTrue();
                await Assert.That(unit.Cross(normal).Length).IsLessThan(5e-13);

                var (sample, velocity) = projected.EvaluateWithDerivative(t);
                var (expected, expectedVelocity) = spring.Plane.Project(point, derivative);
                await Assert.That(double.Hypot(sample.X - expected.X, sample.Y - expected.Y)).IsLessThan(2e-12);
                await Assert.That(double.Hypot(velocity.X - expectedVelocity.X, velocity.Y - expectedVelocity.Y)).IsLessThan(2e-12);
            }
        }
    }

    [Test]
    public async Task Should_refuse_native_springs_with_antipodal_ends_or_a_nonpositive_lift()
    {
        var native = await ReadFixture();
        var cylinder = new SetbackFace(new CylinderSurface3d(Frame3d.Identity, 5), Axes[0]);
        var p = new Point3d(4, -3, 0);
        var tp = new Vector3d(.6, .8, 1).Divide(Math.Sqrt(2));
        var tq = new Vector3d(.6, -.8, 1).Divide(Math.Sqrt(2));
        await Assert.That(native["spring-weight"][0]).IsEqualTo(0d);
        await Assert.That(() => SetbackCorner.CreateSpring(cylinder, p, tp, new(4, 3, 100), tq))
            .Throws<ArgumentException>().WithMessageMatching("*positive weights*");
        await Assert.That(native["spring-antipodal"][0]).IsEqualTo(0d);
        await Assert.That(() => SetbackCorner.CreateSpring(cylinder, p, tp, new(-4, 3, 1), tq))
            .Throws<ArithmeticException>();
    }

    [Test]
    [Arguments("spring-parallel", "run parallel")]
    [Arguments("spring-behind", "cross behind")]
    public async Task Should_refuse_native_springs_when_the_rails_do_not_meet_forward(string key, string reason)
    {
        var native = await ReadFixture();
        var data = native["spring-plane-contact"];
        var p = Vector(data, 0).AsPoint();
        var q = Vector(data, 6).AsPoint();
        var tp = Vector(data, 3);
        var tq = key == "spring-parallel" ? tp : Vector(data, 9);
        if (key == "spring-behind")
            tp = tp.Scale(-1);
        await Assert.That(native[key][0]).IsEqualTo(0d);
        await Assert.That(() => SetbackCorner.CreateSpring(ReadSpringSupport("plane", Transform3d.Identity), p, tp, q, tq))
            .Throws<ArgumentException>().WithMessageMatching($"*{reason}*");
    }

    [Test]
    public async Task Should_refuse_a_projective_hull_reaching_the_angular_singularity()
    {
        var cylinder = new SetbackFace(new CylinderSurface3d(Frame3d.Identity, 5), Axes[0]);
        var plane = SetbackFacePlane.Create(cylinder, new(4, -3, 0), new(4, 3, 1));
        var opposite = new Point3d(-5, 0, 0);
        await Assert.That(plane.TryProjectBezier([HomogeneousPoint3d.FromCartesian(opposite)], out var failed)).IsFalse();
        await Assert.That(failed).IsNull();
        await Assert.That(() => plane.Project(opposite, Axes[2])).Throws<ArithmeticException>();
    }

    private static async Task CheckNet(HomogeneousBSplineCurve curve, double[] controls, Transform3d movement)
    {
        var origin = movement.Transform(default(Point3d)).OffsetFrom(default);
        var points = curve.ControlPoints.ToArray();
        await Assert.That(points.Length * 4).IsEqualTo(controls.Length);
        for (var i = 0; i < points.Length; i++)
        {
            var weight = controls[4 * i + 3];
            var expected = movement.Transform(Vector(controls, 4 * i)).Add(origin.Scale(weight));
            await Assert.That(points[i].Weight).IsEqualTo(weight).Within(2e-13);
            await Assert.That(points[i].Numerator.Subtract(expected).Length).IsLessThan(3e-12);
        }
    }

    private static SetbackFace ReadSpringSupport(string name, Transform3d movement)
    {
        var origin = name switch
        {
            "plane" => new Point3d(0, 0, 1),
            "sphere" => new Point3d(-4, 2, 3),
            _ => new Point3d(4, -6, 3),
        };
        if (!Frame3d.TryCreateFromStep(movement.Transform(origin), movement.Transform(Axes[2]), movement.Transform(Axes[0]), out var frame))
            throw new InvalidOperationException("The spring fixture's frame is invalid.");
        ISurface3d surface = name switch
        {
            "plane" => new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis),
            "cylinder" => new CylinderSurface3d(frame, 10),
            "cone" => new ConeSurface3d(frame, 0, Math.Atan(.5)),
            _ => new SphereSurface3d(frame, 10),
        };
        return new(surface, frame.ZAxis);
    }

    private static Vector3d ProjectField(HomogeneousPoint3d field, Point3d point) =>
        field.Numerator.Subtract(point.OffsetFrom(default).Scale(field.Weight));
}
