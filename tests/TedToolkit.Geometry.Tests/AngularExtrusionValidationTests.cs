using Orientation = TedToolkit.Geometry.LinearExtrusionProfileOrientation;

namespace TedToolkit.Geometry.Tests;

internal sealed class AngularExtrusionValidationTests
{
    private static readonly Ellipse3d Ellipse = new(Frame3d.Identity, 4, 1);
    private static readonly Circle3d Circle = new(Frame3d.Identity, 2);

    /// <summary>Compares profile classification and tangent detection for angular profiles.</summary>
    [Test]
    [Arguments(0, Orientation.Coplanar, true)]
    [Arguments(1, Orientation.Perpendicular, false)]
    [Arguments(2, Orientation.Coplanar, true)]
    [Arguments(3, Orientation.Coplanar, false)]
    [Arguments(4, Orientation.Coplanar, true)]
    [Arguments(5, Orientation.Coplanar, true)]
    [Arguments(6, Orientation.Coplanar, true)]
    [Arguments(7, Orientation.Independent, false)]
    [Arguments(8, Orientation.Independent, false)]
    [Arguments(9, Orientation.Perpendicular, false)]
    [Arguments(10, Orientation.Coplanar, true)]
    public async Task Should_match_native_classification_and_parallel_tangency(int scenario, Orientation orientation, bool tangent)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-angular-validation-{scenario}"];
        var (profile, direction, interval) = Fixture(scenario);
        var extrusion = new LinearExtrusionSurface3d(profile, direction);
        var result = extrusion.ClassifyProfile(interval);
        var nativeOrientation = (int)native[0] switch
        {
            1 => Orientation.Perpendicular,
            2 => Orientation.Independent,
            3 => Orientation.Coplanar,
            _ => Orientation.Undetermined,
        };

        await Assert.That(nativeOrientation).IsEqualTo(orientation);
        await Assert.That(result.Orientation).IsEqualTo(nativeOrientation);
        await Assert.That(native[1] != 0).IsEqualTo(tangent);
        await Assert.That(extrusion.CheckGeometry(new(interval.Min, 0, interval.Max, 2))).IsEqualTo(tangent
            ? LinearExtrusionGeometryIssues.ParallelProfileTangent : LinearExtrusionGeometryIssues.None);
        await Assert.That(Math.Abs(result.ReferencePoint.GetValueOrDefault().Z)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(result.ReferenceDirection.GetValueOrDefault().Z)).IsEqualTo(1).Within(1e-12);
    }

    /// <summary>Checks periodic windows, including a partial interval before the first turn and a multi-turn rectangle.</summary>
    [Test]
    public async Task Should_include_tangent_witnesses_at_ends_and_across_seams()
    {
        var extrusion = new LinearExtrusionSurface3d(Circle, new(0, 1, 0));
        foreach (var domain in new Bounds2d[] { new(-.2, 0, 0, 2), new(0, 0, .2, 2), new(-2 * Math.Tau, 0, .2, 2) })
        {
            await Assert.That(extrusion.CheckGeometry(domain)).IsEqualTo(LinearExtrusionGeometryIssues.ParallelProfileTangent);
            await Assert.That(extrusion.ClassifyProfile(domain.U).Orientation).IsEqualTo(Orientation.Coplanar);
        }
        await Assert.That(extrusion.CheckGeometry(new(.05, 0, .3, 2))).IsEqualTo(LinearExtrusionGeometryIssues.None);

        var circleArc = new CircularArc3d(Circle, Radians(330), Radians(390));
        var bounded = new LinearExtrusionSurface3d(circleArc, new(0, 1, 0));
        await Assert.That(bounded.CheckGeometry(new(Radians(330), 0, Radians(390), 2)))
            .IsEqualTo(LinearExtrusionGeometryIssues.ParallelProfileTangent);
        await Assert.That(bounded.CheckGeometry(new(Radians(320), 0, Radians(355), 2)))
            .IsEqualTo(LinearExtrusionGeometryIssues.OutsideProfile);
    }

    /// <summary>Checks that near-parallel tangent detection still requires the angular tolerance in a placed frame.</summary>
    [Test]
    public async Task Should_measure_an_angular_tangent_in_the_placed_plane()
    {
        await Assert.That(Frame3d.TryCreate(new(10, -3, 8), new(0, 1, 0), new(0, 0, 1), out var frame)).IsTrue();
        var ellipse = new Ellipse3d(frame, 4, 1);
        var narrow = new Bounds2d(Radians(20), 0, Radians(35), 2);
        var projected = frame.XAxis.Scale(-2).Add(frame.YAxis);
        var close = new LinearExtrusionSurface3d(ellipse, projected.Add(frame.ZAxis.Scale(1e-11)));
        var away = new LinearExtrusionSurface3d(ellipse, projected.Add(frame.ZAxis.Scale(1e-4)));
        await Assert.That(close.CheckGeometry(narrow)).IsEqualTo(LinearExtrusionGeometryIssues.ParallelProfileTangent);
        await Assert.That(away.CheckGeometry(narrow)).IsEqualTo(LinearExtrusionGeometryIssues.None);
        var normal = new LinearExtrusionSurface3d(ellipse, frame.ZAxis.Scale(-1)).ClassifyProfile(narrow.U);
        await Assert.That(normal.Orientation).IsEqualTo(Orientation.Perpendicular);
        await Assert.That(Math.Abs(normal.ReferencePoint.GetValueOrDefault().OffsetFrom(frame.Origin).Dot(frame.ZAxis))).IsLessThan(1e-12);
    }

    private static (ICurve3d Profile, Vector3d Direction, ParameterInterval Interval) Fixture(int scenario)
    {
        var full = new ParameterInterval(0, Math.Tau);
        return scenario switch
        {
            0 => (Circle, new(1, 0, 0), full),
            1 => (Circle, new(0, 0, 1), full),
            2 => (Ellipse, new(1, 0, 0), full),
            3 => (new EllipticalArc3d(Ellipse, 0, Radians(30)), new(1, 1, 0), new(0, 1)),
            4 => (Ellipse, new(1, 0, 0), new(Radians(60), Radians(120))),
            5 => (Circle, new(0, 1, 0), new(Radians(330), Radians(390))),
            6 => (new EllipticalArc3d(Ellipse, Radians(120), -Radians(60)), new(1, 0, 0), new(0, 1)),
            7 => (Ellipse, new(1, 0, 1), full),
            8 => (Ellipse, new(1e-7, 0, 1), full),
            9 => (Ellipse, new(5e-12, 0, 1), full),
            _ => (Ellipse, new(-2, 1, 0), new(Radians(20), Radians(35))),
        };
    }

    private static double Radians(double degrees) => degrees * (Math.PI / 180);
}
