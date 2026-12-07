using Orientation = TedToolkit.Geometry.LinearExtrusionProfileOrientation;

namespace TedToolkit.Geometry.Tests;

internal sealed class LinearExtrusionOrientationTests
{
    private static readonly ParameterInterval Unit = new(0, 1);

    /// <summary>Compares the geometric orientation, anchor, and reference direction to the pinned kernel.</summary>
    [Test]
    [Arguments(0, Orientation.Perpendicular)]
    [Arguments(1, Orientation.Perpendicular)]
    [Arguments(2, Orientation.Independent)]
    [Arguments(3, Orientation.Coplanar)]
    [Arguments(4, Orientation.Nonplanar)]
    [Arguments(5, Orientation.Linear)]
    [Arguments(6, Orientation.Linear)]
    [Arguments(7, Orientation.Independent)]
    [Arguments(8, Orientation.Perpendicular)]
    [Arguments(9, Orientation.Perpendicular)]
    [Arguments(10, Orientation.Nonplanar)]
    [Arguments(11, Orientation.Perpendicular)]
    public async Task Should_match_native_orientation_and_reference_geometry(int scenario, Orientation expected)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-profile-orientation-{scenario}"];
        var (profile, direction) = Fixture(scenario);
        var extrusion = new LinearExtrusionSurface3d(profile, direction);
        var actual = extrusion.ClassifyProfile(Unit);
        var nativeKind = (int)native[0] switch
        {
            0 => Orientation.Nonplanar,
            1 => Orientation.Perpendicular,
            2 => Orientation.Independent,
            3 => Orientation.Coplanar,
            4 => Orientation.Linear,
            _ => Orientation.Undetermined,
        };
        var nativePoint = new Point3d(native[1], native[2], native[3]);
        var nativeDirection = new Vector3d(native[4], native[5], native[6]);

        await Assert.That(nativeKind).IsEqualTo(expected);
        await Assert.That(actual.Orientation).IsEqualTo(nativeKind);
        await Assert.That(actual.ReferencePoint.HasValue).IsTrue();
        await Assert.That(actual.ReferenceDirection.HasValue).IsTrue();
        await Assert.That(actual.ReferencePoint.GetValueOrDefault().OffsetFrom(nativePoint).Length).IsLessThan(2e-12);
        await Assert.That(actual.ReferenceDirection.GetValueOrDefault().Subtract(nativeDirection).Length).IsLessThan(2e-12);
    }

    /// <summary>Compares the oriented enclosure itself and checks containment throughout the curve.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(9)]
    [Arguments(10)]
    [Arguments(11)]
    public async Task Should_match_native_control_box_basis_and_intervals(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-profile-orientation-{scenario}"];
        var (profile, _) = Fixture(scenario);
        var box = profile.GetOrientedControlBounds();
        for (var i = 0; i < 3; i++)
        {
            var basis = new Vector3d(native[7 + 3 * i], native[8 + 3 * i], native[9 + 3 * i]);
            await Assert.That(box.GetBasis(i).Subtract(basis).Length).IsLessThan(2e-12);
            var interval = box.GetInterval(i);
            await Assert.That(interval.Min).IsEqualTo(native[16 + 2 * i]).Within(2e-12);
            await Assert.That(interval.Max).IsEqualTo(native[17 + 2 * i]).Within(2e-12);
        }
        for (var i = 0; i <= 80; i++)
        {
            await Assert.That(box.TryInvertAbsolute(profile.Evaluate(i / 80d), out var local)).IsTrue();
            await Assert.That(box.Intervals.Contains(local, 2e-12)).IsTrue();
        }
    }

    /// <summary>Checks that the result uses the trimmed portion and preserves the original parameters.</summary>
    [Test]
    public async Task Should_classify_the_bounded_profile_independently_of_excluded_spans()
    {
        var profile = new BSplineCurve(1, [default, new(1, 0, 0), new(1, 1, 0), new(1, 1, 1)], [0, 0, .25, .75, 1, 1]);
        var sweep = new LinearExtrusionSurface3d(profile, new(0, 0, 1));
        await Assert.That(sweep.ClassifyProfile(Unit).Orientation).IsEqualTo(Orientation.Nonplanar);
        var line = sweep.ClassifyProfile(new(.125, .25));
        await Assert.That(line.Orientation).IsEqualTo(Orientation.Linear);
        await Assert.That(line.ReferencePoint).IsEqualTo(new Point3d(.5, 0, 0));
        await Assert.That(sweep.ClassifyProfile(new(.25, .875)).Orientation).IsEqualTo(Orientation.Coplanar);
        await Assert.That(() => sweep.ClassifyProfile(new(-.1, .25))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sweep.ClassifyProfile(Unit, new(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Checks that a branch with a zero projective weight stays undetermined.</summary>
    [Test]
    public async Task Should_return_no_reference_geometry_for_a_pole_in_the_profile()
    {
        var profile = new HomogeneousBSplineCurve(1, [new(default, 1), new(new(1, 0, 0), -1)], [0, 0, 1, 1]);
        var sweep = new LinearExtrusionSurface3d(profile, new(0, 0, 1));
        await Assert.That(sweep.ClassifyProfile(Unit)).IsEqualTo(default(LinearExtrusionProfileClassification));
    }

    private static (BSplineCurve Profile, Vector3d Direction) Fixture(int scenario)
    {
        var profile = scenario switch
        {
            4 => new BSplineCurve(3, [default, new(1, 1, 0), new(1, 0, 1), new(2, 0, 0)], [0, 0, 0, 0, 1, 1, 1, 1]),
            5 => new(1, [default, new(2, 0, 0)], [0, 0, 1, 1]),
            6 => new(3, [default, new(2, 0, 0), new(2, 0, 0), default], [0, 0, 0, 0, 1, 1, 1, 1]),
            9 => new(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]),
            10 => new(1, [default, new(1, 1, 0), new(1, 0, 1), new(2, 0, 0),
                    new(2, -1, 2), new(3, -1, 1), new(3, 1, 2), new(4, 0, 1)],
                [0, 0, 1d / 7, 2d / 7, 3d / 7, 4d / 7, 5d / 7, 6d / 7, 1, 1]),
            11 => new(2, [default, default, default], [0, 0, 0, 1, 1, 1]),
            _ => new(2, [default, new(1, 1, 0), new(2, 0, 0)], [0, 0, 0, 1, 1, 1]),
        };
        Vector3d direction = scenario switch
        {
            1 => new(0, 0, -1), 2 => new(0, 1, 1), 3 => new(0, 1, 0), 5 => new(1, 0, 0),
            7 => new(1e-7, 0, 1), 8 => new(5e-12, 0, 1), _ => new(0, 0, 1),
        };
        return (profile, direction);
    }
}
