// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the shaft spline planner and its tool construction regressions from the pinned kernel.

namespace TedToolkit.Geometry.Tests;

internal sealed class ShaftSplinePlannerTests
{
    private static readonly ShaftSplineParameters Involute = new()
    {
        Form = ShaftSplineForm.Involute, ToothCount = 20, Length = 20, Module = 1.5, SideClearance = .06, TipClearance = .2,
    };

    private static readonly ShaftSplineParameters Straight = new()
    {
        Form = ShaftSplineForm.Straight, ToothCount = 6, Length = 18, MajorDiameter = 28, MinorDiameter = 23,
        ToothWidth = 6, RootRound = .3, TipTreatment = ToothTipFinish.Treatment.Chamfer, TipSize = .3,
        SideClearance = .05, MajorClearance = .3, MinorClearance = .2, HubRootRound = .2, HubTipRound = .3,
    };

    private static readonly ShaftSplineParameters Serration = new()
    {
        Form = ShaftSplineForm.Serration, ToothCount = 36, Length = 16, MajorDiameter = 20, MinorDiameter = 18.8,
        RootRound = .03, TipTreatment = ToothTipFinish.Treatment.Round, TipSize = .1, SideClearance = .02,
        MajorClearance = .05, MinorClearance = .05, HubRootRound = .03, HubTipRound = .05,
    };

    [Test]
    [Arguments("involute")]
    [Arguments("involute-keyed")]
    [Arguments("straight")]
    [Arguments("straight-keyed")]
    [Arguments("serration-keyed")]
    [Arguments("small-keyed")]
    public async Task Should_match_the_native_dimensions_seams_and_spaced_tooth_order(string key)
    {
        var input = Input(key);
        var plan = ShaftSplinePlanner.CreatePlan(input);
        await MatchPlan(key, plan);
        await Assert.That(plan.Parameters).IsEqualTo(input);
        await Assert.That(plan.Pair.First.MaterialSide).IsEqualTo(ToothMaterialSide.Inside);
        await Assert.That(plan.Pair.Second.MaterialSide).IsEqualTo(ToothMaterialSide.Outside);
        await Assert.That(plan.Pair.RotationRatio).IsEqualTo(1);
        var pitch = Math.Tau / input.ToothCount;
        await Assert.That(plan.ToothPitchRadians).IsEqualTo(pitch).Within(1e-12);
        if (plan.Master is { } master)
        {
            var index = master.Placement.ToothIndex;
            await Assert.That(plan.SpacedTeeth.Length).IsEqualTo(input.ToothCount - 1);
            await Assert.That(plan.SpacedTeeth.Any(entry => entry.ToothIndex == index)).IsFalse();
            await Assert.That(plan.Pair.CycleAngle).IsEqualTo(Math.Tau);
            await Assert.That(plan.Pair.First.Outline.ToothCount).IsEqualTo(1);
            await Assert.That(plan.Pair.Second.Outline.ToothCount).IsEqualTo(1);
            await Assert.That(plan.Dimensions.AssemblyPositions).IsEqualTo(1);
            await Assert.That(plan.HubArcOnShaft!.Value.StartAngle).IsEqualTo(master.HubArc.StartAngle + plan.Pair.SecondStartAngle);
        }
        else
        {
            await Assert.That(plan.SpacedTeeth.Length).IsEqualTo(input.ToothCount);
            await Assert.That(plan.Pair.CycleAngle).IsEqualTo(pitch).Within(1e-12);
            await Assert.That(plan.Dimensions.AssemblyPositions).IsEqualTo(input.ToothCount);
        }
        await Assert.That(plan.ShaftSeamRadians - plan.HubSeamRadians).IsEqualTo(pitch / 2).Within(1e-12);
    }

    [Test]
    [Arguments("involute-keyed")]
    [Arguments("straight-keyed")]
    [Arguments("serration-keyed")]
    public async Task Should_use_planned_reference_teeth_to_form_closed_sweeping_and_cutting_profiles(string key)
    {
        var plan = ShaftSplinePlanner.CreatePlan(Input(key));
        var shaft = plan.Pair.First.Outline;
        var hub = plan.Pair.Second.Outline;
        var margin = ShaftSplinePlanner.GetToolMargin(shaft.MaximumRadius - shaft.MinimumRadius);
        var reach = shaft.MaximumRadius + margin;
        var space = shaft.GetSpaceSection(plan.ReferenceToothAngleRadians, reach);
        var radius = ShaftSplinePlanner.GetCutterRadius(20, shaft.MinimumRadius, reach, margin);
        var cut = space.CreateCutterSection(shaft.MinimumRadius, radius, reach, shaft.Tolerance)!;
        var radial = space.CreateRadialSection(reach, shaft.Tolerance);
        var shaftLoop = shaft.CreateLoop();
        var hubLoop = hub.CreateLoop();
        await Match(key + "-tools", [shaft.MinimumRadius, shaft.MaximumRadius, hub.MinimumRadius, hub.MaximumRadius, margin,
            cut.MiddleAngleRadians, cut.AxisOrigin.X, cut.AxisOrigin.Y, cut.AxisDirection.X, cut.AxisDirection.Y,
            cut.LocalBefore.X, cut.LocalBefore.Y, cut.LocalAfter.X, cut.LocalAfter.Y, Flag(cut.FloorSpans.SequenceEqual(radial.FloorSpans)),
            shaftLoop.Pieces.Length, hubLoop.Pieces.Length]);
        foreach (var segments in new[] { shaftLoop.Segments, hubLoop.Segments, cut.Segments, radial.Segments })
            await Assert.That(new PlanarProfileLoop(segments).IsClosed(1e-9)).IsTrue();
        if (plan.EndChamfer is { } chamfer)
        {
            var end = new EndChamfer(shaft.MaximumRadius, chamfer.RadialSetback, chamfer.AxialSetback, 0);
            await Assert.That(end.TryCreateSection(margin, ToothMaterialSide.Inside, out var section, out _)).IsTrue();
            await Assert.That(section!.Corners.Length).IsEqualTo(3);
        }
    }

    [Test]
    public async Task Should_refit_only_omitted_or_nearly_matching_sizes_and_preserve_tool_allowances()
    {
        await Match("sizing", [ShaftSplinePlanner.GetModuleForMajorRadius(20, .5, .2, 16)!.Value,
            Flag(ShaftSplinePlanner.GetModuleForMajorRadius(0, 0, 0, 10) is null),
            Flag(ShaftSplinePlanner.GetModuleForMajorRadius(20, 0, 0, double.PositiveInfinity) is null),
            ShaftSplinePlanner.GetSameSizeTolerance(.1), ShaftSplinePlanner.GetSameSizeTolerance(25),
            ShaftSplinePlanner.GetSameSizeTolerance(double.NaN), ShaftSplinePlanner.GetToolMargin(-2),
            ShaftSplinePlanner.GetToolMargin(.02), ShaftSplinePlanner.GetToolMargin(3), ShaftSplinePlanner.GetToolMargin(double.NaN),
            ShaftSplinePlanner.GetCutterRadius(7, 4, 6, .25)]);
        var omitted = Involute with { Module = null, ProfileShift = .1 };
        var near = Involute with { Module = 1.50001 };
        var noMajor = Straight with { MajorDiameter = null };
        var closeMajor = Straight with { MajorDiameter = 27.99 };
        var fitted = ShaftSplinePlanner.FitToShaft(omitted, 15.9);
        await Match("fitted-size", [fitted.Module!.Value, ShaftSplinePlanner.FitToShaft(near, 15.75).Module!.Value,
            ShaftSplinePlanner.FitToShaft(Involute, 16).Module!.Value, ShaftSplinePlanner.FitToShaft(noMajor, 14).MajorDiameter!.Value,
            ShaftSplinePlanner.FitToShaft(closeMajor, 14).MajorDiameter!.Value, ShaftSplinePlanner.FitToShaft(Straight, 13).MajorDiameter!.Value]);
        await Assert.That(fitted with { Module = null }).IsEqualTo(omitted);
        await Assert.That(omitted.Module).IsNull();
        await Assert.That(ShaftSplinePlanner.FitToShaft(Straight, 13)).IsEqualTo(Straight);
    }

    [Test]
    public async Task Should_report_the_native_rim_and_cutter_thresholds()
    {
        var rim = await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { Target = ShaftSplineTarget.Both, HubDiameter = 31 }),
            ShaftSplinePlanRefusal.InsufficientHubRim, nameof(Straight.HubDiameter));
        var cutter = await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { CutterDiameter = 6 }),
            ShaftSplinePlanRefusal.CutterTooSmall, nameof(Straight.CutterDiameter));
        await Match("thresholds", [rim.Minimum!.Value, cutter.Minimum!.Value]);
        await Assert.That(ShaftSplinePlanner.GetCutterRadius(Math.BitIncrement(cutter.Minimum.Value), 11.5, 14.25, .25)).IsGreaterThan(3);
    }

    [Test]
    public async Task Should_refuse_the_same_dimensions_and_shapes_before_making_any_geometry()
    {
        await Match("input-refusals", Enumerable.Repeat(1d, 20).ToArray());
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Involute with { Length = double.NaN }), ShaftSplinePlanRefusal.Nonfinite, nameof(Involute.Length));
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Involute with { Length = 0 }), ShaftSplinePlanRefusal.OutOfRange, nameof(Involute.Length));
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Involute with { Module = null }), ShaftSplinePlanRefusal.Required, nameof(Involute.Module));
        var invClearance = await Refuses(() => ShaftSplinePlanner.CreatePlan(Involute with { SideClearance = null }),
            ShaftSplinePlanRefusal.Required, nameof(Involute.SideClearance));
        await Assert.That(invClearance.RequiredUnit).IsEqualTo("mm total on the pitch circle");
        var straightClearance = await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { SideClearance = null }),
            ShaftSplinePlanRefusal.Required, nameof(Straight.SideClearance));
        await Assert.That(straightClearance.RequiredUnit).IsEqualTo("mm each side perpendicular to the flank");
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Involute with { HubDiameter = 40 }), ShaftSplinePlanRefusal.HubDiameterWithoutHub, nameof(Involute.HubDiameter));
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Involute with { Target = ShaftSplineTarget.Hub }), ShaftSplinePlanRefusal.HubDiameterRequired, nameof(Involute.HubDiameter));
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { Target = ShaftSplineTarget.Both, HubDiameter = 1e6 }),
            ShaftSplinePlanRefusal.OutOfRange, nameof(Straight.HubDiameter));
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Involute with { MasterAngleDegrees = 0 }), ShaftSplinePlanRefusal.MasterAngleWithoutForm, nameof(Involute.MasterAngleDegrees));
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Involute with { Master = MasterSplineForm.WideTooth, MasterAngleDegrees = 361 }),
            ShaftSplinePlanRefusal.OutOfRange, nameof(Involute.MasterAngleDegrees));
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { CutterDiameter = 1e6 }), ShaftSplinePlanRefusal.InvalidCutterDiameter, nameof(Straight.CutterDiameter));
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { EndChamfer = new(AngleDegrees: 50) }),
            ShaftSplinePlanRefusal.ChamferShapeWithoutSize, "EndChamfer.AngleDegrees");
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { EntryChamfer = new(.5, .3, 40) }),
            ShaftSplinePlanRefusal.ConflictingChamferShape, "EntryChamfer.RadialSetback");
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { EntryChamfer = new(.5, double.NaN) }),
            ShaftSplinePlanRefusal.OutOfRange, "EntryChamfer.RadialSetback");
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { EndChamfer = new(.5, AngleDegrees: 90) }),
            ShaftSplinePlanRefusal.OutOfRange, "EndChamfer.AngleDegrees");
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { EndChamfer = new(-.5) }),
            ShaftSplinePlanRefusal.OutOfRange, nameof(Straight.EndChamfer));
        var reversed = await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { MinorDiameter = 28 }),
            ShaftSplinePlanRefusal.InvalidGeometry, nameof(Straight.MinorDiameter));
        await Assert.That(reversed.Detail).IsEqualTo(nameof(StraightToothRefusal.MinorNotSmaller));
        var round = await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { HubRootRound = 1 }),
            ShaftSplinePlanRefusal.InvalidGeometry, nameof(Straight.HubRootRound));
        await Assert.That(round.Detail).IsEqualTo(nameof(StraightToothRefusal.HubRootRoundsTooClose));
        var pressure = await Refuses(() => ShaftSplinePlanner.CreatePlan(Involute with { PressureAngleDegrees = 65 }),
            ShaftSplinePlanRefusal.OutOfRange, nameof(Involute.PressureAngleDegrees));
        await Assert.That(pressure.Maximum).IsEqualTo(50d);
        await Refuses(() => ShaftSplinePlanner.CreatePlan(Straight with { TipSize = null }), ShaftSplinePlanRefusal.Required, nameof(Straight.TipSize));
    }

    private static ShaftSplineParameters Input(string key) => key switch
    {
        "involute" => Involute,
        "involute-keyed" => Involute with { Target = ShaftSplineTarget.Both, HubDiameter = 40, Master = MasterSplineForm.ToothLeftOut,
            MasterAngleDegrees = 271.3, FormClearance = .05, HubRootRound = .3, CutterDiameter = 20,
            EndChamfer = new(.4, AngleDegrees: 32), EntryChamfer = new(.25, .6) },
        "straight" => Straight with { PressureAngleDegrees = double.NaN, Module = double.NaN },
        "straight-keyed" => Straight with { Target = ShaftSplineTarget.Both, HubDiameter = 34, Master = MasterSplineForm.ToothLeftOut,
            EndChamfer = new(.5), EntryChamfer = new(0) },
        "serration-keyed" => Serration with { Target = ShaftSplineTarget.Hub, HubDiameter = 27, Master = MasterSplineForm.WideTooth,
            MasterAngleDegrees = -35.7, EntryChamfer = new(.2, AngleDegrees: 60) },
        "small-keyed" => Straight with { ToothCount = 2, ToothWidth = 4, Master = MasterSplineForm.WideTooth, MasterAngleDegrees = 90 },
        _ => throw new ArgumentOutOfRangeException(nameof(key)),
    };

    private static double[] Describe(ShaftSplinePlan plan)
    {
        var d = plan.Dimensions;
        return [d.ToothCount, d.ShaftMajorDiameter, d.ShaftMinorDiameter, d.HubMajorDiameter, d.HubMinorDiameter,
            d.SideClearanceEach, d.TipGap, d.RootGap, d.TurningPlayDegrees, d.AssemblyPositions,
            plan.ToothPitchRadians, plan.ReferenceToothAngleRadians, plan.ShaftSeamRadians, plan.HubSeamRadians, plan.Pair.CycleAngle, plan.Pair.SecondStartAngle,
            plan.Pair.First.Outline.ToothCount, plan.Pair.Second.Outline.ToothCount, plan.Pair.First.Outline.Tolerance, plan.Pair.Second.Outline.Tolerance,
            .. Option(d.PitchDiameter), .. Option(d.BaseDiameter), .. Option(d.FormDiameter), .. Option(d.IsUndercut is { } u ? Flag(u) : null),
            .. Option(d.SharpTipDiameter), .. Option(d.FormGap), .. Option(d.FlankTolerance), .. Option(d.MasterToothIndex),
            .. Option(d.MasterTurnDegrees), .. Option(plan.Master?.MiddleRadians), .. Describe(plan.EndChamfer), .. Describe(plan.EntryChamfer),
            .. (plan.HubArcOnShaft is { } a ? new[] { 1, a.Radius, a.StartAngle, a.EndAngle } : new double[4]),
            .. plan.SpacedTeeth.SelectMany(tooth => new[] { tooth.ToothIndex, tooth.AngleRadians })];
    }

    private static double[] Describe(ShaftSplineChamferSize? chamfer) => chamfer is { } c ? [1, c.AxialSetback, c.RadialSetback] : [0, 0, 0];
    private static double[] Option(double? value) => [Flag(value.HasValue), value.GetValueOrDefault()];
    private static double Flag(bool value) => value ? 1 : 0;

    private static async Task<ShaftSplinePlanException> Refuses(Action call, ShaftSplinePlanRefusal reason, string parameter)
    {
        var error = await Assert.That(call).Throws<ShaftSplinePlanException>();
        await Assert.That(error!.Reason).IsEqualTo(reason);
        await Assert.That(error.ParameterName).IsEqualTo(parameter);
        return error;
    }

    private static async Task MatchPlan(string key, ShaftSplinePlan plan)
    {
        var observations = await SolidCoreReference.ReadObservations("shaft_spline_plans", "TEDTOOLKIT_SHAFT_SPLINE_PLANS_REFERENCE");
        var actual = Describe(plan);
        var expected = observations[key];
        if (key == "serration-keyed")
        {
            // The native radius comparison can select either end of the same concentric root arc.
            // Both choices must produce the same merged boundary and a replacement of one pitch.
            const int radius = 47, start = 48, end = 49;
            const double angleTolerance = 1e-12;
            var unkeyed = ShaftSplinePlanner.CreatePlan(plan.Parameters with { Master = null, MasterAngleDegrees = null });
            var root = unkeyed.Pair.Second.Outline.ToothPieces.OfType<ToothOutlinePiece.Arc>()
                .Single(arc => arc.Center == default && arc.Role == ToothOutlineRole.Root);
            var merged = plan.Pair.Second.Outline.ToothPieces.OfType<ToothOutlinePiece.Arc>()
                .Single(arc => arc.Center == default && arc.Role == ToothOutlineRole.Root && arc.Sweep > plan.ToothPitchRadians);
            var phase = plan.Pair.SecondStartAngle;
            var placement = plan.Master!.Placement;
            var center = placement.RotationRadians + plan.ToothPitchRadians * placement.ToothIndex + phase;
            var shift = Math.CopySign(root.Sweep, center - expected[start]);
            var mergedStart = merged.StartAngle + phase;
            await Assert.That(Math.Abs(expected[start] - center)).IsEqualTo(root.Sweep / 2).Within(angleTolerance);
            await Assert.That(merged.Radius).IsEqualTo(expected[radius]).Within(angleTolerance);
            await Assert.That(mergedStart).IsEqualTo(expected[start] + Math.Min(0, shift)).Within(angleTolerance);
            await Assert.That(mergedStart + merged.Sweep).IsEqualTo(expected[end] + Math.Max(0, shift)).Within(angleTolerance);
            await Assert.That(actual[end] - actual[start]).IsEqualTo(plan.ToothPitchRadians).Within(angleTolerance);
            if ((actual[start] < center) != (expected[start] < center))
            {
                expected = (double[])expected.Clone();
                expected[start] += shift;
                expected[end] += shift;
            }
        }
        await SplineSpaceTests.Match(actual, expected, key);
    }

    private static async Task Match(string key, double[] actual)
    {
        var observations = await SolidCoreReference.ReadObservations("shaft_spline_plans", "TEDTOOLKIT_SHAFT_SPLINE_PLANS_REFERENCE");
        await SplineSpaceTests.Match(actual, observations[key], key);
    }
}
