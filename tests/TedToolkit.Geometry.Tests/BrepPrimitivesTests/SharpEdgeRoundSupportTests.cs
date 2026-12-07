namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SharpEdgeRoundSupportTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Circle3d Rim = new(Frame3d.Identity.Translate(new(0, 0, 10)), 7);

    /// <summary>Reopens the sharp support to the cylinder over the full selected line interval.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_support_the_line_over_the_smaller_fan(bool swapNormals)
    {
        var line = new Line3d(new(1.5, 0, -6), new(0, 0, 2));
        var support = Read(line, new(3, 13), swapNormals ? X : Y, swapNormals ? Y : X, 5.5, 3);
        await Assert.That(support.FanParameter).IsEqualTo(SurfaceParameterAxis.U);
        await Assert.That(support.Domain).IsEqualTo(new Bounds2d(0, 0, Math.PI / 2, 20));
        await Assert.That(support.ReopeningOffset).IsEqualTo(3d);
        await CheckFan(support, (u, v) => new(1.5, 0, v), (u, v) => new(Math.Cos(u), Math.Sin(u), 0));
        await Assert.That(support.Pipe is CylinderSurface3d).IsTrue();
        await Assert.That(() => support.Evaluate(-1, 10)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => support.Evaluate(1, double.NaN)).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Uses the radial direction at the authored arc parameter and keeps the full circular spine.</summary>
    [Test]
    public async Task Should_support_a_circle_across_its_full_sweep()
    {
        var arc = new CircularArc3d(Rim, Math.PI / 4, 3 * Math.PI / 4);
        var support = Read(arc, new(Math.PI / 4, 3 * Math.PI / 4), Z, Y, Math.PI / 2, 10);
        await Assert.That(support.FanParameter).IsEqualTo(SurfaceParameterAxis.V);
        await Assert.That(support.Domain.Min.Y).IsEqualTo(0d).Within(1e-14);
        await Assert.That(support.Domain.Max.Y).IsEqualTo(Math.PI / 2).Within(1e-14);
        await Assert.That(support.ReopeningOffset).IsEqualTo(10d);
        await CheckCircularFan(support);
        await Assert.That(support.Pipe is ToroidalSurface3d).IsTrue();
    }

    /// <summary>Uses the regular pipe tangent plane in a rotated chart and refuses a sheared circle frame.</summary>
    [Test]
    public async Task Should_preserve_a_rotated_chart_and_refuse_a_sheared_circle()
    {
        if (!Frame3d.TryCreateOrthonormal(new(6, -3, 4), new(1, 2, -.7), new(2, -1, 5), out var frame) ||
            !Frame3d.TryCreate(default, X, new(8e-13, 1, 0), out var sheared))
            throw new InvalidOperationException("The circle test frames must be representable.");

        var circle = new Circle3d(frame, 7);
        var support = Read(circle, new(0, Math.Tau), frame.ZAxis, frame.XAxis, 0, 10);
        const double u = .71;
        const double v = .39;
        var sample = support.Evaluate(u, v);
        var pipe = support.Pipe.EvaluateWithDerivatives(u, v);
        await Assert.That(sample.Point.OffsetFrom(circle.Evaluate(u)).Length).IsLessThan(1e-12);
        await Assert.That(Math.Abs(sample.Normal.Dot(pipe.DerivativeU))).IsLessThan(1e-12);
        await Assert.That(Math.Abs(sample.Normal.Dot(pipe.DerivativeV))).IsLessThan(1e-12);
        await Assert.That(sample.Point.Along(sample.Normal, support.ReopeningOffset).OffsetFrom(pipe.Point).Length).IsLessThan(1e-12);

        await Assert.That(Math.Abs(sheared.XAxis.Dot(sheared.YAxis))).IsGreaterThan(7e-13);
        await Assert.That(ExactRoundBuilder.TryCreateSharpEdgeRoundSupport(new Circle3d(sheared, 7), new(0, Math.Tau),
            Z, X, 0, 10, out var failed)).IsFalse();
        await Assert.That(failed).IsNull();
    }

    /// <summary>Retains the outward limit on the clipped support where the toroidal pipe touches its axis.</summary>
    [Test]
    public async Task Should_clip_the_torus_fan_at_its_axial_fold()
    {
        var support = Read(Rim, new(0, Math.Tau), Z, new(-1, 0, 0), 0, 10);
        var fold = Math.Acos(-.7);
        await Assert.That(support.Domain.Min.Y).IsEqualTo(Math.PI / 2).Within(1e-14);
        await Assert.That(support.Domain.Max.Y).IsEqualTo(fold).Within(1e-14);
        await CheckCircularFan(support);

        var pipe = support.Pipe.Evaluate(1, support.Domain.Max.Y);
        await Assert.That(double.Hypot(pipe.X, pipe.Y)).IsLessThan(1e-12);
        await Assert.That(pipe.Z).IsEqualTo(10 + Math.Sqrt(51)).Within(1e-12);
        var limit = support.Evaluate(1, support.Domain.Max.Y);
        await Assert.That(limit.Normal.Z).IsEqualTo(Math.Sqrt(51) / 10).Within(1e-13);
        await Assert.That(limit.Point.Z).IsEqualTo(10d);
    }

    /// <summary>Uses the short fan across the tube-angle seam and keeps its continuous unwrapped bounds.</summary>
    [Test]
    public async Task Should_keep_the_twenty_degree_fan_crossing_one_eighty()
    {
        var support = Read(Rim, new(0, Math.Tau), RadialNormal(170), RadialNormal(-170), 0, 3);
        await Assert.That(support.Domain.Min.Y).IsEqualTo(Radians(170)).Within(1e-14);
        await Assert.That(support.Domain.Max.Y).IsEqualTo(Radians(190)).Within(1e-14);
        await CheckCircularFan(support);
        await Assert.That(support.Pipe is TorusSurface3d).IsTrue();
    }

    /// <summary>Refuses a fan with no regular toroidal part, or with two disconnected parts.</summary>
    [Test]
    [Arguments(143.13010235415598, 180d)]
    [Arguments(130d, -130d)]
    public async Task Should_refuse_an_empty_or_disconnected_fan_after_clipping(double first, double second)
    {
        await Assert.That(ExactRoundBuilder.TryCreateSharpEdgeRoundSupport(Rim, new(0, Math.Tau),
            RadialNormal(first), RadialNormal(second), 0, 10, out var support)).IsFalse();
        await Assert.That(support).IsNull();
    }

    /// <summary>Refuses a noncircular ellipse, parallel normals, and a half-turn fan.</summary>
    [Test]
    public async Task Should_refuse_unsupported_spines_and_flat_or_opposed_normals()
    {
        var ellipse = new Ellipse3d(Frame3d.Identity, 3, 2);
        await Assert.That(ExactRoundBuilder.TryCreateSharpEdgeRoundSupport(ellipse, new(0, Math.PI / 2),
            Z, X, Math.PI / 4, 1, out var support)).IsFalse();
        await Assert.That(support).IsNull();

        var segment = new LineSegment3d(default, new(0, 0, 2));
        foreach (var second in new[] { X, new Vector3d(-1, 0, 0) })
        {
            await Assert.That(ExactRoundBuilder.TryCreateSharpEdgeRoundSupport(segment, new(0, 1),
                X, second, .5, 3, out support)).IsFalse();
            await Assert.That(support).IsNull();
        }

        await Assert.That(ExactRoundBuilder.TryCreateSharpEdgeRoundSupport(segment, new(0, 1),
            X, Y, .5, 1e-12, out support)).IsFalse();
        await Assert.That(support).IsNull();
    }

    private static Task CheckCircularFan(SharpEdgeRoundSupport support)
    {
        return CheckFan(support, (u, v) => new(7 * Math.Cos(u), 7 * Math.Sin(u), 10),
            (u, v) => new(Math.Cos(v) * Math.Cos(u), Math.Cos(v) * Math.Sin(u), Math.Sin(v)));
    }

    private static async Task CheckFan(SharpEdgeRoundSupport support, Func<double, double, Point3d> spine,
        Func<double, double, Vector3d> fanNormal)
    {
        for (var i = 0; i <= 2; i++)
        for (var j = 0; j <= 2; j++)
        {
            var u = support.Domain.U.Evaluate(i / 2d);
            var v = support.Domain.V.Evaluate(j / 2d);
            var expected = spine(u, v);
            var normal = fanNormal(u, v);
            var sample = support.Evaluate(u, v);
            await Assert.That(sample.Point.OffsetFrom(expected).Length).IsLessThan(1e-12);
            await Assert.That(sample.Normal.Subtract(normal).Length).IsLessThan(1e-12);
            var reopened = sample.Point.Along(sample.Normal, support.ReopeningOffset);
            await Assert.That(reopened.OffsetFrom(support.Pipe.Evaluate(u, v)).Length).IsLessThan(1e-12);
        }
    }

    private static SharpEdgeRoundSupport Read(ICurve3d spine, ParameterInterval interval, Vector3d first,
        Vector3d second, double at, double radius) =>
        ExactRoundBuilder.TryCreateSharpEdgeRoundSupport(spine, interval, first, second, at, radius, out var result)
            ? result : throw new InvalidOperationException("The source example must define a sharp-edge support.");

    private static Vector3d RadialNormal(double degrees) =>
        new(Math.Cos(Radians(degrees)), 0, Math.Sin(Radians(degrees)));

    private static double Radians(double degrees) => degrees * (Math.PI / 180);
}
