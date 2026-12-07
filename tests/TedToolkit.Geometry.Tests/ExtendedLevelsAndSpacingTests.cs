// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class ExtendedLevelsAndSpacingTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly AnalyticSurfaceDefinition.Sphere Sphere = new(default, 5);
    private static readonly AnalyticSurfaceDefinition.Cone Cone = new(default, Z, Math.PI / 4);
    private static readonly AnalyticSurfaceDefinition.Torus Torus = new(default, Z, 20, 6);

    [Test]
    [Arguments("level-plane")]
    [Arguments("level-near-parallel")]
    [Arguments("level-in-plane")]
    [Arguments("level-cylinder")]
    [Arguments("level-generator")]
    [Arguments("level-multiple")]
    [Arguments("level-far-sphere")]
    [Arguments("level-empty")]
    [Arguments("level-no-plane")]
    [Arguments("level-cone")]
    [Arguments("level-cone-linear")]
    [Arguments("level-envelope")]
    [Arguments("level-torus-pair")]
    [Arguments("level-torus-hole")]
    [Arguments("level-torus-four")]
    [Arguments("level-torus-tangent")]
    [Arguments("level-torus-reversed")]
    public async Task Should_match_the_native_ordered_intersections_of_untrimmed_supports(string key)
    {
        if (key == "level-envelope")
        {
            var accepted = SurfaceOperations.TryGetTorusEnvelopeLevels(new(0, 0, 2), 6, 1, new(0, 0, 1), X, Y, out var envelope);
            await Compare(key, [accepted ? 1 : 0, .. envelope]);
            return;
        }
        Point3d[] three = [new(3, 0, 0)];
        (AnalyticSurfaceDefinition Surface, Vector3d U, Vector3d V, Point3d[] Points) input = key switch
        {
            "level-plane" => (new AnalyticSurfaceDefinition.Plane(new(0, 0, 7), Z), X, Y, three),
            "level-near-parallel" => (new AnalyticSurfaceDefinition.Plane(new(0, 0, 1), new(1, 0, 1e-10)), X, Y, [default]),
            "level-in-plane" => (new AnalyticSurfaceDefinition.Plane(default, X), X, Y, [default]),
            "level-cylinder" => (new AnalyticSurfaceDefinition.Cylinder(default, Y, 5), X, Y, three),
            "level-generator" => (new AnalyticSurfaceDefinition.Cylinder(default, Y, 5), Z, X, three),
            "level-multiple" => (Sphere, X, Y, [new(3, 0, 0), new(5, 0, 0), new(7, 0, 0), new(0, 0, 2)]),
            "level-far-sphere" => (new AnalyticSurfaceDefinition.Sphere(new(0, 0, 2e6), 5), X, Y, three),
            "level-empty" => (Sphere, X, Y, []),
            "level-no-plane" => (Sphere, X, X, three),
            "level-cone" => (Cone, X, Y, three),
            "level-cone-linear" => (Cone, new(1, 0, -1), Y, three),
            "level-torus-pair" => (Torus, X, Y, [new(20, 0, 0), new(20, 7, 0)]),
            "level-torus-hole" => (Torus, X, Y, [default]),
            "level-torus-four" => (Torus, Y, Z, [new(0, 0, 3)]),
            "level-torus-tangent" => (Torus, Y, Z, [new(0, 0, 6)]),
            "level-torus-reversed" => (Torus, Z, Y, [new(20, 0, 3)]),
            _ => throw new InvalidOperationException("Unknown reference case."),
        };
        var success = SurfaceOperations.TryGetExtendedLevels(input.Surface, input.U, input.V, input.Points, out var levels);
        await Compare(key, [success ? 1 : 0, .. levels]);
    }

    [Test]
    public async Task Should_give_the_same_four_torus_hits_when_the_plane_normal_is_reversed()
    {
        Point3d origin = new(1, 2, 3);
        await Assert.That(AnalyticSurfaceQueries.TryGetExtendedLevels(Torus, Y, Z, [origin], out var forward)).IsTrue();
        await Assert.That(AnalyticSurfaceQueries.TryGetExtendedLevels(Torus, Z, Y, [origin], out var reverse)).IsTrue();
        await Assert.That(forward.Length).IsEqualTo(4);
        await Assert.That(reverse.Length).IsEqualTo(4);
        for (var i = 0; i < forward.Length; i++)
        {
            var t = forward[i];
            var radiusDifference = double.Hypot(origin.X + t, origin.Y) - 20;
            await Assert.That(radiusDifference * radiusDifference + origin.Z * origin.Z).IsEqualTo(36).Within(1e-9);
            await Assert.That(t + reverse[^(i + 1)]).IsEqualTo(0).Within(1e-10);
        }
    }

    [Test]
    [Arguments("space-row")]
    [Arguments("space-odd")]
    [Arguments("space-no-pitch")]
    [Arguments("space-pitch-tie")]
    [Arguments("space-shuffled")]
    [Arguments("space-circle")]
    [Arguments("space-part-circle")]
    [Arguments("space-large-circle")]
    [Arguments("space-large-row")]
    [Arguments("space-short-axis")]
    [Arguments("space-no-pattern")]
    [Arguments("space-opposite-axis")]
    [Arguments("space-shared")]
    [Arguments("space-near-duplicate")]
    [Arguments("space-skew")]
    [Arguments("space-zero-axis")]
    [Arguments("space-nonfinite")]
    [Arguments("space-outside")]
    [Arguments("space-single")]
    [Arguments("space-over-limit")]
    public async Task Should_match_native_projected_order_gaps_pitch_and_input_refusals(string key)
    {
        var items = GetItems(key);
        var expected = await Native(key);
        if (expected[0] == -1)
        {
            await Assert.That(() => RoundItemSpacingOperations.Measure(items)).Throws<ArgumentException>();
            return;
        }
        var result = RoundItemSpacingOperations.Measure(items);
        List<double> actual = [(double)result.Pattern, result.Span, result.IsEven ? 1 : 0, .. Present(result.Pitch),
            result.Order.Length, .. result.Order.Select(i => (double)i), result.Gaps.Length];
        foreach (var gap in result.Gaps)
        {
            actual.Add(gap.Length);
            actual.AddRange(Coordinates(gap.Centers.Start));
            actual.AddRange(Coordinates(gap.Centers.End));
            await Assert.That(gap.Centers.Start.Z).IsEqualTo(items[0].Center.Z);
            await Assert.That(gap.Centers.End.Z).IsEqualTo(items[0].Center.Z);
        }
        actual.Add(result.OddGaps.Length);
        actual.AddRange(result.OddGaps.Select(i => (double)i));
        if (result.Circle is { } circle)
        {
            actual.AddRange([1, circle.Diameter, .. Coordinates(circle.Center), .. Present(circle.PitchDegrees), .. circle.AnglesDegrees]);
            await Assert.That(circle.AnglesDegrees.Sum()).IsEqualTo(360).Within(1e-9);
        }
        else
            actual.Add(0);
        await Compare(key, [.. actual], key == "space-large-circle" ? 1e-5 : 1e-9);
    }

    private static RoundItem[] GetItems(string key) => key switch
    {
        "space-row" => [.. Enumerable.Range(0, 5).Select(i => new RoundItem(new(22.5 + 88.75 * i, 20, i % 2), Z))],
        "space-odd" => Line(0, 88.75, 266.25, 355),
        "space-no-pitch" => Line(0, 10, 25, 45),
        "space-pitch-tie" => Line(0, 10, 30, 40, 60),
        "space-shuffled" => [.. new double[] { 2, 3, 0, 1 }.Select(t => new RoundItem(new(3 * t, 4 * t, 7), new(0, 0, -2)))],
        "space-circle" => Circle(new(10, -5, 3), 15, 195, 75, 315, 135, 255),
        "space-part-circle" => Circle(default, 0, 60, 120, 180),
        "space-large-circle" => [new(new(1e9, 1e9, 0), Z), new(new(-1e9, 1e9, 0), Z), new(new(-1e9, -1e9, 0), Z), new(new(1e9, -1e9, 0), Z)],
        "space-large-row" => Line(0, 1, 2e6),
        "space-short-axis" => [new(default, new(0, 0, 5e-13)), Item(5), Item(10)],
        "space-no-pattern" => [Item(0), Item(10), new(new(10, 10, 0), Z), new(new(3, 4, 0), Z)],
        "space-opposite-axis" => [Item(0), new(new(5, 0, 4), new(0, 0, -1))],
        "space-shared" => [Item(0), Item(5), new(new(5, 0, 9), Z)],
        "space-near-duplicate" => Line(0, .00001, 100),
        "space-skew" => [Item(0), Item(5), new(new(9, 0, 0), X)],
        "space-zero-axis" => [new(default, default), Item(5)],
        "space-nonfinite" => Line(0, double.NaN),
        "space-outside" => Line(0, 1.00001e9),
        "space-single" => Line(0),
        "space-over-limit" => [.. Enumerable.Repeat(Item(0), 65)],
        _ => throw new InvalidOperationException("Unknown reference case."),
    };

    private static RoundItem[] Line(params double[] x) => x.Select(Item).ToArray();
    private static RoundItem Item(double x) => new(new(x, 0, 0), Z);
    private static RoundItem[] Circle(Point3d center, params double[] angles) => angles.Select(angle =>
    {
        var (sin, cos) = Math.SinCos(double.DegreesToRadians(angle));
        return new RoundItem(new(center.X + 40 * cos, center.Y + 40 * sin, center.Z), Z);
    }).ToArray();

    private static double[] Present(double? value) => value is { } v ? [1, v] : [0, 0];
    private static double[] Coordinates(Point3d point) => [point.X, point.Y, point.Z];

    private static async Task Compare(string key, double[] actual, double tolerance = 1e-9)
    {
        var expected = await Native(key);
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance).Because($"{key}, value {i}");
    }

    private static async Task<double[]> Native(string key) =>
        (await SolidCoreReference.ReadObservations("extended_levels_and_spacing", "TEDTOOLKIT_EXTENDED_LEVELS_AND_SPACING_REFERENCE"))[key];
}
