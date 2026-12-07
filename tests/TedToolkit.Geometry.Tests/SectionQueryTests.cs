// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SectionQueryTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Vector3d XY = new(1, 1, 0);
    private static readonly Quadrilateral3d Target = new(new(-100, -100, 0), new(10, -100, 0), new(10, 16, 0), new(-100, 16, 0));
    private static readonly Quadrilateral3d DiagonalSection = new(new(-8, 8, -1), new(8, -8, -1), new(8, -8, 1), new(-8, 8, 1));
    private static readonly SectionRoundBar Near = new(new(default, new(100, 0, 0)), 10);
    private static readonly SectionRoundBar Far = new(new(new(0, 100, 0), new(100, 100, 0)), 10);
    private static readonly Quadrilateral3d Slanted = new(new(45, -5, -3), new(55, -5, -3), new(55, 5, 2), new(45, 5, 2));
    private static readonly Point3d End = new(50, 0, 0);

    [Test]
    [Arguments("turn-sharp")]
    [Arguments("turn-reversed")]
    [Arguments("turn-filleted")]
    [Arguments("turn-box")]
    [Arguments("turn-circle")]
    [Arguments("turn-empty")]
    public async Task Should_measure_sharp_and_filleted_corners_in_traversal_order(string key)
    {
        Point2d[] angle = [default, new(4, 0), new(4, 1), new(1, 1), new(1, 4), new(0, 4)];
        var segments = key switch
        {
            "turn-sharp" => Lines(angle),
            "turn-reversed" => Lines(angle.Reverse().ToArray()),
            "turn-box" => Lines([default, new(4, 0), new(4, 1), new(0, 1)]),
            "turn-filleted" => Lines([default, new(4, 0), new(4, 1), new(2, 1), new(1, 2), new(1, 4), new(0, 4)]),
            "turn-circle" => Enumerable.Range(0, 4).Select(i => (PlanarProfileSegment)new ProfileArc(default, 4, i * Math.PI / 2, Math.PI / 2)).ToArray(),
            _ => [],
        };
        if (key == "turn-filleted")
            segments[3] = new ProfileArc(new(2, 2), 1, -Math.PI / 2, -Math.PI / 2);
        var result = SectionOperations.MeasureCornerTurns(PlanarProfileConverter.ToRecord(new PlanarProfileLoop([.. segments])));
        var finite = double.IsFinite(result.SharpestTurn);
        await Compare(key, [result.Winding, finite ? result.SharpestTurn : 0, finite ? 1 : 0, result.IsOpenSection ? 1 : 0,
            .. result.InwardArcs.Select(value => value ? 1d : 0d)]);
        if (!finite)
            await Assert.That(result.SharpestTurn).IsEqualTo(double.PositiveInfinity);
    }

    [Test]
    [Arguments("box-vertex")]
    [Arguments("box-away")]
    [Arguments("box-edge")]
    [Arguments("box-alone")]
    [Arguments("box-axial")]
    [Arguments("box-collapsed")]
    [Arguments("box-invalid")]
    [Arguments("box-bad-corner")]
    [Arguments("round-rise")]
    [Arguments("round-diagonal")]
    [Arguments("round-axial")]
    [Arguments("round-miss")]
    [Arguments("round-bad-radius")]
    [Arguments("round-bad-axis")]
    [Arguments("round-edge")]
    [Arguments("round-limit")]
    [Arguments("round-unengaged")]
    [Arguments("round-past-axis")]
    [Arguments("round-bad-limit")]
    [Arguments("round-degenerate")]
    [Arguments("round-double-root")]
    [Arguments("round-tilted")]
    public async Task Should_match_signed_exits_maximum_reach_and_invalid_inputs(string key)
    {
        var expected = await Native(key);
        if (expected[0] == -1)
        {
            if (key == "round-bad-limit")
                await Assert.That(() => QueryReach(key)).Throws<ArgumentOutOfRangeException>();
            else
                await Assert.That(() => QueryReach(key)).Throws<ArgumentException>();
            if (key == "box-invalid")
                await Assert.That(SectionOperations.ReachThroughBox(default, default, [DiagonalSection], Target)).IsNull();
            return;
        }
        double? result = QueryReach(key);
        await Assert.That(result.HasValue).IsEqualTo(expected[0] == 1).Because(key);
        if (result is { } value)
            await Assert.That(value).IsEqualTo(expected[1]).Within(1e-9).Because(key);
    }

    [Test]
    public async Task Should_find_edge_extrema_beyond_the_corners_and_reference_point()
    {
        var box = SectionOperations.ReachThroughBox(default, XY, [DiagonalSection], Target);
        await Assert.That(box!.Value).IsEqualTo(13 * Math.Sqrt(2)).Within(1e-9);
        await Assert.That(box.Value).IsGreaterThan(SectionQueries.ExitThroughBox(default, XY, Target)!.Value);

        var round = SectionOperations.ReachThroughRounds(End, Z, [Slanted], [Near, Far], 1000);
        var swept = 0d;
        for (var i = 0; i <= 4000; i++)
        {
            var p = Slanted.EvaluateParallelogram(.5, i / 4000d);
            swept = Math.Max(swept, SectionQueries.ExitThroughRound(p, Z, Near) ?? 0);
        }
        await Assert.That(round).IsEqualTo(5 * Math.Sqrt(5) + .5).Within(1e-9);
        await Assert.That(round - swept).IsLessThan(1e-5);
        await Assert.That(round).IsGreaterThan(SectionQueries.ExitThroughRound(Slanted.BottomLeft, Z, Near)!.Value);
    }

    [Test]
    public async Task Should_measure_levels_in_the_plane_frame_and_clamp_reach_behind_it()
    {
        var direction = new Vector3d(1, 2, -2);
        var (u, v) = SectionQueries.GetSquareAxes(direction);
        await Compare("square-axes", [u.X, u.Y, u.Z, v.X, v.Y, v.Z]);
        await Assert.That(u.Cross(v).Subtract(direction.Scale(1d / 3)).Length).IsLessThan(1e-12);
        var body = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4));
        var reach = SectionOperations.GetReachPast(body, new(1, 1, 1), new(1, 2, 3));
        await Compare("body-reach-diagonal", [reach]);
        await Assert.That(reach).IsEqualTo(Math.Sqrt(14)).Within(1e-9);
        await Compare("body-reach-behind", [SectionOperations.GetReachPast(body, new(0, 0, 10), Z)]);
        var levels = SectionOperations.GetLevelsAlong(body, new(1, 1, 1), new(0, 2, 0), new(0, 1, -3));
        await Compare("body-levels", [levels.Min, levels.Max]);
        await Assert.That(() => SectionOperations.GetLevelsAlong(body, default, X, X)).Throws<ArgumentException>();
    }

    private static double? QueryReach(string key) => key switch
    {
        "box-vertex" => SectionQueries.ExitThroughBox(DiagonalSection.BottomLeft, XY, Target),
        "box-away" => SectionQueries.ExitThroughBox(new(20, 0, 0), X, Target),
        "box-edge" => SectionQueries.ReachThroughBox(default, XY, [DiagonalSection], Target),
        "box-alone" => SectionQueries.ReachThroughBox(default, XY, [], Target),
        "box-axial" => SectionQueries.ReachThroughBox(default, Z, [DiagonalSection], Target),
        "box-collapsed" => SectionQueries.ReachThroughBox(default, XY, [], default),
        "box-invalid" => SectionQueries.ReachThroughBox(default, default, [DiagonalSection], Target),
        "box-bad-corner" => SectionQueries.ReachThroughBox(default, XY, [DiagonalSection with { TopLeft = new(double.NaN, 0, 0) }], Target),
        "round-rise" => SectionQueries.ExitThroughRound(new(5, 0, 0), Z.Scale(2), Near),
        "round-diagonal" => SectionQueries.ExitThroughRound(new(0, 0, -30), new(1, 0, 1), Near),
        "round-axial" => SectionQueries.ExitThroughRound(default, X, Near),
        "round-miss" => SectionQueries.ExitThroughRound(new(0, 0, 20), Y, Near),
        "round-bad-radius" => SectionQueries.ExitThroughRound(default, Z, Near with { Radius = double.NaN }),
        "round-bad-axis" => SectionQueries.ExitThroughRound(default, Z, Near with { Axis = new(default, new(double.PositiveInfinity, 0, 0)) }),
        "round-edge" => SectionQueries.ReachThroughRounds(End, Z, [Slanted], [Near, Far], 1000),
        "round-limit" => SectionQueries.ReachThroughRounds(End, Z, [Slanted], [Near], 4),
        "round-unengaged" => SectionQueries.ReachThroughRounds(End, Z, [Slanted], [Far], 1000),
        "round-past-axis" => SectionQueries.ReachThroughRounds(new(120, 0, 0), Z, [], [Near], 1000),
        "round-bad-limit" => SectionQueries.ReachThroughRounds(End, Z, [], [Near], double.NaN),
        "round-degenerate" => SectionQueries.ReachThroughRounds(default, Z, [], [new(default, 2)], 5),
        "round-double-root" => SectionQueries.ReachThroughRounds(default, Z,
            [new(new(-1, -9.4, 0), new(1, -9.4, 0), new(1, 2.1, 0), new(-1, 2.1, 0))],
            [new(new(new(-100, .5, 0), new(100, .5, 0)), 10)], 1000),
        "round-tilted" => Tilted(),
        _ => throw new ArgumentException("The section fixture is not recognized.", nameof(key)),
    };

    private static double Tilted()
    {
        var h = Math.Sqrt(.5);
        Point3d Corner(double a, double b) => new(a * h, b, -a * h);
        var section = new Quadrilateral3d(Corner(-5, -2), Corner(5, -2), Corner(5, 2), Corner(-5, 2));
        return SectionQueries.ReachThroughRounds(default, new(h, 0, h), [section], [new(new(new(-100, 0, 0), new(100, 0, 0)), 10)], 1000);
    }

    private static PlanarProfileSegment[] Lines(Point2d[] points) => points.Select((p, i) => (PlanarProfileSegment)new ProfileLine(p, points[(i + 1) % points.Length])).ToArray();

    internal static async Task Compare(string key, double[] actual, double tolerance = 1e-9)
    {
        var expected = await Native(key);
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance).Because($"{key}, value {i}");
    }

    internal static async Task<double[]> Native(string key) =>
        (await SolidCoreReference.ReadObservations("section_and_cope", "TEDTOOLKIT_SECTION_AND_COPE_REFERENCE"))[key];
}
