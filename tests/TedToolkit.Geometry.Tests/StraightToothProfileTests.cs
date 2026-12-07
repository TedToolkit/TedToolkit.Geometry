// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the straight profile construction, fit and turning regressions in solidcore/src/teeth/tests/straight.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class StraightToothProfileTests
{
    private const double FitTolerance = 2e-5;
    private static readonly StraightSplineShaftProfile Sharp = new(6, 28, 23, 6, 0, ToothTipFinish.Plain);
    private static readonly StraightSplineShaftProfile Chamfer = Sharp with { RootRoundRadius = .3, TipFinish = ToothTipFinish.Chamfer(.3) };
    private static readonly StraightSplineShaftProfile Round = Chamfer with { TipFinish = ToothTipFinish.Round(.4) };
    private static readonly SerrationShaftProfile Flat = new(36, 20, 18.8, 90, ToothTipFinish.Plain, 0);
    private static readonly SerrationShaftProfile Rounded = Flat with { RootRoundRadius = .03, TipFinish = ToothTipFinish.Round(.1) };
    private static readonly StraightToothHubFit StraightFit = new(.05, .3, .2, .2, .3);
    private static readonly StraightToothHubFit SerrationFit = new(.02, .05, .05, .03, .05);

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_match_every_exact_piece_of_a_straight_shaft_and_its_hub(int index)
    {
        StraightSplineShaftProfile[] cases = [Sharp, Chamfer, Round, new(10, 52, 46, 5, .4, ToothTipFinish.Chamfer(.4))];
        var shaft = cases[index];
        var cut = shaft.CreateOutline(1e-3);
        var hub = StraightFit.CreateHub(shaft);
        var opening = hub.CreateOutline(1e-3);
        await Match($"straight-{index}", [hub.MajorDiameter, hub.MinorDiameter, hub.SpaceWidth, .. Describe(cut), .. Describe(opening)]);
        await CheckFlank(cut, new(0, 1), shaft.ToothWidth / 2);
        await CheckFlank(opening, new(0, 1), hub.SpaceWidth / 2);
        await Assert.That(hub.SpaceWidth - shaft.ToothWidth).IsEqualTo(2 * StraightFit.SideClearance).Within(1e-12);
        await Assert.That(cut.MinimumRadius).IsEqualTo(shaft.MinorDiameter / 2).Within(1e-12);
        await Assert.That(cut.MaximumRadius).IsEqualTo(shaft.MajorDiameter / 2).Within(1e-12);
    }

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    public async Task Should_match_serration_flanks_corners_and_sharp_tip_intersection(int index)
    {
        var (shaft, fit) = Serration(index);
        var cut = shaft.CreateOutline(1e-3);
        var hub = fit.CreateHub(shaft);
        var (major, minor) = hub.GetDiameters();
        var apex = shaft.GetSharpTipRadius();
        var opening = hub.CreateOutline(1e-3);
        await Match($"serration-{index}", [apex, major, minor, .. Describe(cut), .. Describe(opening)]);
        var angle = double.DegreesToRadians(shaft.FlankAngleDegrees) / 2;
        var normal = new Vector2d(Math.Sin(angle), Math.Cos(angle));
        var quarter = Math.PI / (2 * shaft.ToothCount);
        var mean = (shaft.MajorDiameter + shaft.MinorDiameter) / 4;
        var level = mean * (normal.X * Math.Cos(quarter) + normal.Y * Math.Sin(quarter));
        await CheckFlank(cut, normal, level);
        await CheckFlank(opening, normal, level + fit.SideClearance);
        await Assert.That(apex * normal.X).IsEqualTo(level).Within(1e-12);
    }

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    public async Task Should_find_the_native_first_contact_for_straight_splines(int index)
    {
        (StraightSplineShaftProfile Shaft, double Side)[] cases = [(Chamfer, .05), (Chamfer, .15), (Round, .05), (Round, .15),
            (Sharp, 0), (Chamfer with { ToothCount = 3, ToothWidth = 4 }, .05)];
        var (shaft, side) = cases[index];
        var fit = StraightFit with { SideClearance = side };
        await CheckPlay($"straight-play-{index}", fit.CreatePair(shaft, FitTolerance), fit.MeasureTurningPlay(shaft),
            Math.Min(side, fit.MinorClearance));
    }

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    public async Task Should_find_the_native_first_contact_for_serrations(int index)
    {
        var (shaft, fit) = Serration(index);
        await CheckPlay($"serration-play-{index}", fit.CreatePair(shaft, FitTolerance), fit.MeasureTurningPlay(shaft), fit.SideClearance);
    }

    [Test]
    [Arguments("straight-keyed")]
    [Arguments("serration-keyed")]
    [Arguments("full-round-keyed")]
    public async Task Should_allow_assembly_at_the_selected_angle_for_straight_and_serrated_master_splines(string key)
    {
        var (pair, reach) = key switch
        {
            "serration-keyed" => (SerrationFit.CreatePair(Rounded, .6 / 600), 1d),
            "full-round-keyed" => ((StraightFit with { HubRootRoundRadius = 0, HubTipRoundRadius = 0 }).CreatePair(
                Sharp with { ToothWidth = 2, TipFinish = ToothTipFinish.Round(1) }, 1e-3), 3d),
            _ => (StraightFit.CreatePair(Chamfer, 2.5 / 600), 3d),
        };
        var values = new List<double>();
        var pitch = pair.First.Outline.PitchAngle;
        foreach (var form in new[] { MasterSplineForm.ToothLeftOut, MasterSplineForm.WideTooth })
        {
            var keyed = MasterSpline.Create(pair, form, 271.3).Pair;
            var aligned = keyed.MeasureCycle(6, reach).Minimum!.Value.Distance;
            var wrong = Distance(keyed, pitch, reach);
            var free = Distance(pair, pitch, reach);
            values.AddRange([aligned, wrong, free]);
            await Assert.That(aligned > 0 && wrong < 0 && free > 0).IsTrue();
        }
        await Match(key, [.. values]);
    }

    [Test]
    public async Task Should_refuse_profiles_that_overlap_and_corners_that_violate_clearance()
    {
        await Match("refusals", Enumerable.Repeat(1d, 14).ToArray());
        await Refuses(() => (Chamfer with { ToothCount = 12, ToothWidth = 6.5 }).CreateOutline(1e-3), StraightToothRefusal.TeethMeetAtRoot);
        await Refuses(() => (Chamfer with { ToothWidth = 24 }).CreateOutline(1e-3), StraightToothRefusal.FlankMissesCircles);
        await Refuses(() => (Chamfer with { TipFinish = ToothTipFinish.Round(3.5) }).CreateOutline(1e-3), StraightToothRefusal.TipCornersMeet);
        await Assert.That(() => (Chamfer with { TipFinish = ToothTipFinish.Chamfer(4) }).CreateOutline(1e-3)).Throws<StraightToothException>();
        await Assert.That(() => (Chamfer with { RootRoundRadius = 5 }).CreateOutline(1e-3)).Throws<StraightToothException>();
        await Refuses(() => (Chamfer with { MinorDiameter = 28 }).CreateOutline(1e-3), StraightToothRefusal.MinorNotSmaller);
        await Assert.That(() => (Chamfer with { ToothCount = 1 }).CreateOutline(1e-3)).Throws<ArgumentOutOfRangeException>();
        await Refuses(() => (StraightFit with { HubRootRoundRadius = 1 }).CreateHub(Chamfer), StraightToothRefusal.HubRootRoundsTooClose);
        await Refuses(() => (StraightFit with { HubTipRoundRadius = 0 }).CreateHub(Chamfer), StraightToothRefusal.HubTipsTooClose);
        await Refuses(() => (StraightFit with { MinorClearance = 3 }).CreateHub(Chamfer), StraightToothRefusal.MinorClearanceTooLarge);
        await Assert.That(() => (Flat with { FlankAngleDegrees = 150 }).CreateOutline(1e-3)).Throws<StraightToothException>();
        await Assert.That(() => (Flat with { ToothCount = 200 }).CreateOutline(1e-3)).Throws<StraightToothException>();
        await Assert.That(() => (Flat with { FlankAngleDegrees = double.NaN }).CreateOutline(1e-3)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => (StraightFit with { MajorClearance = double.PositiveInfinity }).CreateHub(Chamfer)).Throws<ArgumentOutOfRangeException>();
    }

    private static (SerrationShaftProfile Shaft, StraightToothHubFit Fit) Serration(int index) => index switch
    {
        0 => (Flat, SerrationFit with { HubRootRoundRadius = 0, HubTipRoundRadius = 0 }),
        1 => (Rounded, SerrationFit),
        _ => (new(24, 30, 28.2, 60, ToothTipFinish.Chamfer(.08), .1), SerrationFit with { HubRootRoundRadius = .05, HubTipRoundRadius = .15 }),
    };

    private static async Task CheckPlay(string key, ToothPair pair, double play, double expectedClearance)
    {
        var centered = Distance(pair, 0);
        var forward = Distance(pair, play);
        var backward = Distance(pair, -play);
        var beyond = Distance(pair, 1.2 * play);
        await Match(key, [play, centered, forward, backward, beyond]);
        await Assert.That(centered).IsEqualTo(expectedClearance).Within(2 * FitTolerance);
        await Assert.That(forward).IsEqualTo(0).Within(2 * FitTolerance);
        await Assert.That(backward).IsEqualTo(0).Within(2 * FitTolerance);
        if (play > 1e-12)
            await Assert.That(beyond).IsLessThan(0);
        else
            await Assert.That(expectedClearance).IsEqualTo(0);
    }

    private static double Distance(ToothPair pair, double phase, double reach = .5) =>
        (pair with { SecondStartAngle = phase }).MeasureGapAt(0, reach)!.Value.Distance;

    private static async Task CheckFlank(ToothOutline outline, Vector2d normal, double offset)
    {
        var above = outline.ToothPieces.OfType<ToothOutlinePiece.Line>().Single(line => line.Role == ToothOutlineRole.Flank && line.From.Y > 0);
        await Assert.That(normal.Dot(above.From.OffsetFrom(default))).IsEqualTo(offset).Within(1e-12);
        await Assert.That(normal.Dot(above.To.OffsetFrom(default))).IsEqualTo(offset).Within(1e-12);
    }

    private static double[] Describe(ToothOutline outline) => [outline.ToothCount, outline.ToothPieces.Length, outline.Tolerance,
        outline.MinimumRadius, outline.MaximumRadius, .. outline.ToothPieces.SelectMany(Describe)];

    private static double[] Describe(ToothOutlinePiece piece)
    {
        var role = piece.Role switch { ToothOutlineRole.Flank => 0, ToothOutlineRole.Tip => 1, ToothOutlineRole.Root => 2, _ => 3 };
        return piece switch
        {
            ToothOutlinePiece.Line line => [0, role, line.From.X, line.From.Y, line.To.X, line.To.Y, 0],
            ToothOutlinePiece.Arc arc => [1, role, arc.Center.X, arc.Center.Y, arc.Radius, arc.StartAngle, arc.Sweep],
            _ => throw new InvalidOperationException("The profile should contain only lines and arcs."),
        };
    }

    private static async Task Refuses(Action action, StraightToothRefusal refusal)
    {
        var exception = await Assert.That(action).Throws<StraightToothException>();
        await Assert.That(exception?.Reason).IsEqualTo(refusal);
    }

    private static async Task Match(string key, double[] actual)
    {
        var expected = await SolidCoreReference.ReadObservations("straight_tooth_profiles", "TEDTOOLKIT_STRAIGHT_TOOTH_PROFILES_REFERENCE");
        await SplineSpaceTests.Match(actual, expected[key], key);
    }
}
