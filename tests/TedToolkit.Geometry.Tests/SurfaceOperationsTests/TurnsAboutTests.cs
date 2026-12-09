// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/turns_about.rs.

using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TurnsAboutTests
{
    private static Coordinate3 Z => new(0, 0, 1);
    private static FrameRecord Identity => new(default, new(1, 0, 0), new(0, 1, 0));

    /// <summary>Checks the stored axis of each supported surface and the placed axis in world coordinates.</summary>
    [Test]
    [Arguments("cylinder-axis", true)]
    [Arguments("cylinder-reverse-shift", true)]
    [Arguments("cone-offset", false)]
    [Arguments("cone-tilt", false)]
    [Arguments("sphere-chart-axis", true)]
    [Arguments("sphere-other-axis", false)]
    [Arguments("plane", false)]
    [Arguments("torus-zero-direction", false)]
    [Arguments("torus-axis", true)]
    [Arguments("placed-world-axis", true)]
    [Arguments("placed-local-axis", false)]
    public async Task Should_match_the_pinned_axis_decisions(string name, bool expected)
    {
        var cylinder = new CylinderSurfaceRecord(Identity, 3);
        var cone = new ConeSurfaceRecord(Identity, 2, .3);
        var sphere = new SphereSurfaceRecord(new(new(1, 2, 3), new(0, 1, 0), new(0, 0, 1)), 12.5);
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        var torus = new TorusSurfaceRecord(Identity, 5, 1, 0);
        (SurfaceRecord Surface, Coordinate3 Origin, Coordinate3 Axis, double Reach) query = name switch
        {
            "cylinder-axis" => (cylinder, default, Z, 50),
            "cylinder-reverse-shift" => (cylinder, new(0, 0, -7), new(0, 0, -2), 50),
            "cone-offset" => (cone, new(10, 0, 0), Z, 50),
            "cone-tilt" => (cone, default, new(0, 1, 1), 50),
            "sphere-chart-axis" => (sphere, new(5, 2, 3), new(1, 0, 0), 25),
            "sphere-other-axis" => (sphere, new(1, 2, 3), Z, 25),
            "plane" => (plane, default, Z, 50),
            "torus-zero-direction" => (torus, default, default, 50),
            "torus-axis" => (torus, new(0, 0, 4), Z, 50),
            "placed-world-axis" => (PlacedRevolution(), new(5, 3, 0), new(0, 1, 0), 50),
            "placed-local-axis" => (PlacedRevolution(), default, Z, 50),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };

        await Assert.That(SurfaceOperations.TurnsAbout(query.Surface, query.Origin, query.Axis, 1e-6, query.Reach)).IsEqualTo(expected);
    }

    /// <summary>Checks the tolerance and sampling distance on both sides of the axes.</summary>
    [Test]
    [Arguments(1d, .0005, true)]
    [Arguments(-1d, -.0005, true)]
    [Arguments(10d, .0005, false)]
    public async Task Should_check_tilt_over_the_reach(double reach, double tolerance, bool expected)
    {
        var cylinder = new CylinderSurfaceRecord(Identity, 3);

        await Assert.That(SurfaceOperations.TurnsAbout(cylinder, default, new(1e-4, 0, 1), tolerance, reach)).IsEqualTo(expected);
    }

    /// <summary>Checks the native frame's skew and degenerate axis canonicalization at its stored origin.</summary>
    [Test]
    [Arguments("skew")]
    [Arguments("parallel")]
    [Arguments("zero-x")]
    [Arguments("zero-y")]
    [Arguments("zero-pair")]
    public async Task Should_use_the_canonicalized_named_axis(string name)
    {
        Coordinate3 x = new(1, 0, 0), y = new(0, 1, 0), origin = new(1, 1, 1);
        (Coordinate3 StoredX, Coordinate3 StoredY, Coordinate3 Axis, Coordinate3 Other) query = name switch
        {
            "skew" => (new(2, 0, 0), new(1, 3, 0), Z, x),
            "parallel" => (y, new(0, 2, 0), x, Z),
            "zero-x" => (default, new(0, 2, 0), new(-1, 0, 0), Z),
            "zero-y" => (new(2, 0, 0), default, new(0, -1, 0), Z),
            "zero-pair" => (default, default, Z, x),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var cylinder = new CylinderSurfaceRecord(new(origin, query.StoredX, query.StoredY), 3);

        await Assert.That(SurfaceOperations.TurnsAbout(cylinder, origin, query.Axis, 1e-6, 50)).IsTrue();
        await Assert.That(SurfaceOperations.TurnsAbout(cylinder, origin, query.Other, 1e-6, 50)).IsFalse();
    }

    /// <summary>Checks the native structural conversion limit for a placed surface's nested profile.</summary>
    [Test]
    [Arguments(15, true)]
    [Arguments(16, false)]
    public async Task Should_check_the_placed_profile_depth(int intersections, bool expected)
    {
        var placed = PlacedRevolution();
        var atY = new PlaneSurfaceRecord(default, new(1, 0, 0), Z);
        var atX = new PlaneSurfaceRecord(new(2, 0, 0), new(0, 1, 0), Z);
        var profile = placed.Profile;
        for (var i = 0; i < intersections; i++)
            profile = new SurfaceIntersectionCurveRecord(atY, atX, profile, 1e-6);

        await Assert.That(SurfaceOperations.TurnsAbout(placed with { Profile = profile }, new(5, 3, 0),
            new(0, 1, 0), 1e-6, 50)).IsEqualTo(expected);
    }

    /// <summary>Refuses unusable comparison data and a placement that collapses the stored axis.</summary>
    [Test]
    public async Task Should_refuse_an_unusable_axis_or_sample()
    {
        var cylinder = new CylinderSurfaceRecord(Identity, 3);
        var wrongFrame = cylinder with { Frame = Identity with { XAxis = new(double.NaN, 0, 0) } };
        var placed = PlacedRevolution();
        var collapsed = placed with { PlacementMatrix = placed.PlacementMatrix.SetItem(9, 0) };

        await Assert.That(SurfaceOperations.TurnsAbout(wrongFrame, default, Z, 1e-6, 50)).IsFalse();
        await Assert.That(SurfaceOperations.TurnsAbout(cylinder, new(double.NaN, 0, 0), Z, 1e-6, 50)).IsFalse();
        await Assert.That(SurfaceOperations.TurnsAbout(cylinder, default, Z, double.PositiveInfinity, 50)).IsFalse();
        await Assert.That(SurfaceOperations.TurnsAbout(cylinder, default, Z, 1e-6, double.NaN)).IsFalse();
        await Assert.That(SurfaceOperations.TurnsAbout(collapsed, new(5, 0, 0), new(0, 1, 0), 1e-6, 50)).IsFalse();
    }

    private static PlacedRevolutionSurfaceRecord PlacedRevolution() =>
        new(new SegmentRecord(new(2, 0, 0), new(2, 0, 10)), default, Z,
            [1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 5, 0, 0, 1], true);
}
