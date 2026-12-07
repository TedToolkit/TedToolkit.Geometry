// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the behavioral tests in solidcore/src/teeth/tests/master_spline.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class MasterSplineTests
{
    private const double Tolerance = 1.35 * 1.5 / 600;
    private const ToothMaterialSide Inside = ToothMaterialSide.Inside;
    private const ToothMaterialSide Outside = ToothMaterialSide.Outside;
    private const ToothOutlineCircle Smallest = ToothOutlineCircle.Smallest;
    private const ToothOutlineCircle Largest = ToothOutlineCircle.Largest;
    private const MasterSplineForm LeftOut = MasterSplineForm.ToothLeftOut;
    private const MasterSplineForm Wide = MasterSplineForm.WideTooth;

    [Test]
    [Arguments(MasterSplineForm.ToothLeftOut, "left-out")]
    [Arguments(MasterSplineForm.WideTooth, "wide")]
    public async Task Should_choose_the_same_tooth_or_space_including_half_pitch_ties(MasterSplineForm form, string key)
    {
        (int Teeth, double Angle)[] cases = [(20, -360), (20, 360), (20, -135), (20, 271.3), (20, 9), (20, -9), (20, 0),
            (2, 90), (2, 0), (2_000, 183.4)];
        var placements = cases.Select(c => MasterSpline.GetPlacement(c.Teeth, form, c.Angle)).ToArray();
        await Match(key + "-placement", [.. placements.SelectMany(Describe)]);
        for (var i = 0; i < cases.Length; i++)
        {
            var placement = placements[i];
            var (teeth, angle) = cases[i];
            await Assert.That(placement.MiddleInPitches * (Math.Tau / teeth) + placement.RotationRadians)
                .IsEqualTo(double.DegreesToRadians(angle)).Within(1e-12);
            await Assert.That(Math.Abs(placement.RotationRadians) <= Math.PI / teeth + 1e-12).IsTrue();
        }
        await Assert.That(placements[form == LeftOut ? 4 : 6].RotationRadians).IsEqualTo(-Math.PI / 20).Within(1e-12);
    }

    [Test]
    [Arguments(MasterSplineForm.ToothLeftOut, "left-out")]
    [Arguments(MasterSplineForm.WideTooth, "wide")]
    public async Task Should_key_the_same_period_and_keep_the_axes_and_hub_phase(MasterSplineForm form, string key)
    {
        var plain = Involute();
        double[] angles = [-360, 360, -135, 271.3];
        for (var i = 0; i < angles.Length; i++)
        {
            var keyed = MasterSpline.Create(plain, form, angles[i]);
            await Match($"{key}-keyed-{i}", [.. Describe(keyed.Placement), keyed.MiddleRadians,
                .. Describe(keyed.Pair, keyed.ShaftArc, keyed.HubArc)]);
            await Assert.That(keyed.MiddleRadians).IsEqualTo(double.DegreesToRadians(angles[i])).Within(1e-12);
            await Assert.That(keyed.Pair.First.Outline.ToothCount).IsEqualTo(1);
            await Assert.That(keyed.Pair.Second.Outline.ToothCount).IsEqualTo(1);
            await Assert.That(keyed.Pair.CycleAngle).IsEqualTo(Math.Tau);
            await Assert.That(keyed.ShaftArc.EndAngle - keyed.ShaftArc.StartAngle).IsEqualTo(plain.First.Outline.PitchAngle).Within(1e-12);
        }
        var axis = new Point2d(4, -2);
        var offset = plain with { First = plain.First with { Axis = axis }, Second = plain.Second with { Axis = axis }, SecondStartAngle = .001 };
        var atTooth = MasterSpline.CreatePair(offset, form, 3);
        await Match(key + "-offset", Describe(atTooth.Pair, atTooth.ShaftArc, atTooth.HubArc));
        await Assert.That(atTooth.Pair.First.MaterialSide).IsEqualTo(Inside);
        await Assert.That(atTooth.Pair.Second.MaterialSide).IsEqualTo(Outside);
        await Assert.That(atTooth.Pair.SecondStartAngle).IsEqualTo(offset.SecondStartAngle);
    }

    [Test]
    [Arguments(MasterSplineForm.ToothLeftOut, "left-out")]
    [Arguments(MasterSplineForm.WideTooth, "wide")]
    public async Task Should_keep_aligned_clearance_and_bind_after_one_pitch(MasterSplineForm form, string key)
    {
        const double reach = 2.5;
        var plain = Involute();
        var keyed = MasterSpline.Create(plain, form, 271.3).Pair;
        var pitch = plain.First.Outline.PitchAngle;
        var original = plain.MeasureCycle(6, reach).Minimum!.Value.Distance;
        var aligned = keyed.MeasureCycle(6, reach).Minimum!.Value.Distance;
        var wrong = (keyed with { SecondStartAngle = pitch }).MeasureGapAt(0, reach)!.Value.Distance;
        var free = (plain with { SecondStartAngle = pitch }).MeasureGapAt(0, reach)!.Value.Distance;
        await Match(key + "-gaps", [original, aligned, wrong, free]);
        await Assert.That(aligned).IsGreaterThanOrEqualTo(original - Tolerance);
        await Assert.That(wrong).IsLessThan(0);
        await Assert.That(free).IsGreaterThan(0);
    }

    [Test]
    [Arguments(ToothOutlineCircle.Smallest, "smallest")]
    [Arguments(ToothOutlineCircle.Largest, "largest")]
    public async Task Should_coalesce_concentric_arcs_while_conserving_the_authored_sweep(ToothOutlineCircle circle, string key)
    {
        var shaft = Involute().First.Outline;
        var replaced = MasterSpline.ReplacePeriod(shaft, Inside, circle, 0);
        var span = replaced.Arc;
        var pitch = shaft.PitchAngle;
        await Match(key, [.. Describe(span), .. Describe(replaced.Outline, span)]);
        var result = replaced.Outline.ToothPieces;
        var before = OnCircle(shaft, span).ToArray();
        var after = OnCircle(replaced.Outline, span).ToArray();
        var joined = shaft.ToothPieces.Length * (shaft.ToothCount - 1) + 1 - result.Length;
        await Assert.That(joined is >= 0 and <= 2).IsTrue();
        await Assert.That(joined == 0).IsEqualTo(before.Length == 0);
        await Assert.That(after.Sum(arc => arc.Sweep)).IsEqualTo(before.Sum(arc => arc.Sweep) * (shaft.ToothCount - 1) + pitch).Within(1e-10);
        var replacement = after.Single(arc => arc.Sweep > pitch - 1e-12);
        var index = result.IndexOf(replacement);
        await Assert.That(after.Cast<ToothOutlinePiece>().Contains(result[(index + result.Length - 1) % result.Length])).IsFalse();
        await Assert.That(after.Cast<ToothOutlinePiece>().Contains(result[(index + 1) % result.Length])).IsFalse();
        await Assert.That(ToothOutline.PositiveModulo(-span.StartAngle, Math.Tau)).IsLessThanOrEqualTo(pitch + 1e-12);
    }

    [Test]
    public async Task Should_assign_the_replacement_role_by_material_when_there_is_no_concentric_arc()
    {
        var split = Curved(11, true);
        var roles = from side in new[] { Inside, Outside }
            from circle in new[] { Smallest, Largest }
            let replaced = MasterSpline.ReplacePeriod(split, side, circle, 0)
            select Role(replaced.Outline.ToothPieces.OfType<ToothOutlinePiece.Arc>().Single().Role);
        await Match("arc-roles", roles.ToArray());
    }

    [Test]
    public async Task Should_rotate_the_entire_outline_without_changing_spline_parameters_or_piece_roles()
    {
        var spline = new ToothSplineCurve(1, [new(2, 0), new(0, 2)], [3, 3, 5, 5]);
        var outline = ToothOutline.Create(4, [new ToothOutlinePiece.Spline(spline, ToothOutlineRole.Flank)], 1e-3);
        var turned = outline.Rotate(Math.PI / 2);
        var rotatedCurve = (ToothOutlinePiece.Spline)turned.ToothPieces.Single();
        await Assert.That(rotatedCurve.Curve.Domain).IsEqualTo(spline.Domain);
        await Assert.That(rotatedCurve.Role).IsEqualTo(ToothOutlineRole.Flank);
        await Assert.That(turned.ToothCount).IsEqualTo(outline.ToothCount);
        await Assert.That(turned.Tolerance).IsEqualTo(outline.Tolerance);
        var midpoint = rotatedCurve.Curve.Evaluate(4);
        await Assert.That(midpoint.X).IsEqualTo(-1).Within(1e-12);
        await Assert.That(midpoint.Y).IsEqualTo(1).Within(1e-12);
    }

    [Test]
    public async Task Should_refuse_the_same_invalid_placement_and_incompatible_pairs()
    {
        var plain = Involute();
        var outline = plain.First.Outline;
        await Match("refusals", Enumerable.Repeat(1d, 15).ToArray());
        await Assert.That(() => MasterSpline.GetPlacement(1, Wide, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => MasterSpline.GetPlacement(2_001, Wide, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => MasterSpline.GetPlacement(20, LeftOut, -361)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => MasterSpline.GetPlacement(20, LeftOut, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => MasterSpline.CreatePair(plain, LeftOut, 20)).Throws<ArgumentOutOfRangeException>();
        await Refusal(() => outline.Rotate(double.NaN), MasterSplineRefusal.NonfiniteAngle);
        await Refusal(() => MasterSpline.ReplacePeriod(outline, Inside, Largest, double.PositiveInfinity), MasterSplineRefusal.NonfiniteAngle);
        var once = MasterSpline.ReplacePeriod(outline, Inside, Smallest, 0).Outline;
        await Assert.That(() => MasterSpline.ReplacePeriod(once, Inside, Smallest, 0)).Throws<ArgumentOutOfRangeException>();
        await Refusal(() => MasterSpline.ReplacePeriod(Curved(11, false), Inside, Largest, 0), MasterSplineRefusal.MissingLargestJoint);
        await Refusal(() => MasterSpline.ReplacePeriod(Curved(9, false), Inside, Smallest, 0), MasterSplineRefusal.MissingSmallestJoint);
        ToothPair[] incompatible = [plain with { Second = Involute(19).Second },
            plain with { Second = plain.Second with { Axis = new(4, -2) } },
            plain with { Second = plain.Second with { MaterialSide = Inside } }, plain with { RotationRatio = -1 }];
        foreach (var pair in incompatible)
            await Refusal(() => MasterSpline.CreatePair(pair, Wide, 0), MasterSplineRefusal.IncompatiblePair);
        await Refusal(() => MasterSpline.CreatePair(plain with { SecondStartAngle = double.NaN }, Wide, 0), MasterSplineRefusal.NonfiniteHubPhase);
    }

    private static ToothOutline Curved(double middle, bool split)
    {
        var points = Enumerable.Range(0, 17).Select(i =>
        {
            var share = i / 16d;
            var r = 10 + (middle - 10) * (1 - Math.Abs(2 * share - 1));
            var (sine, cosine) = Math.SinCos(share * (Math.Tau / 6));
            return new Point2d(r * cosine, r * sine);
        }).ToArray();
        const ToothOutlineRole role = ToothOutlineRole.Flank;
        ToothOutlinePiece[] pieces = split
            ? [new ToothOutlinePiece.Polyline([.. points[..9]], role), new ToothOutlinePiece.Polyline([.. points[8..]], role)]
            : [new ToothOutlinePiece.Polyline([.. points], role)];
        return ToothOutline.Create(6, pieces, 1e-3);
    }

    private static ToothPair Involute(int teeth = 20) => new InvoluteHubFit(.06, .5, .2, .3, .05)
        .CreatePair(new(1.5, teeth, 30, .5, .85, 0, .4, 0), Tolerance);

    private static double[] Describe(MasterSplinePlacement p) => [p.ToothIndex, p.MiddleInPitches, p.RotationRadians];
    private static double[] Describe(MasterSplineArc a) => [a.Radius, a.StartAngle, a.EndAngle];

    private static double[] Describe(ToothPair pair, MasterSplineArc shaft, MasterSplineArc hub) =>
        [pair.CycleAngle, pair.RotationRatio, pair.SecondStartAngle, pair.First.Axis.X, pair.First.Axis.Y, pair.Second.Axis.X, pair.Second.Axis.Y,
            .. Describe(shaft), .. Describe(hub), .. Describe(pair.First.Outline, shaft), .. Describe(pair.Second.Outline, hub)];

    private static double[] Describe(ToothOutline outline, MasterSplineArc span)
    {
        var arcs = OnCircle(outline, span).ToArray();
        var longest = arcs.MaxBy(arc => arc.Sweep);
        return [outline.ToothCount, outline.ToothPieces.Length, outline.Tolerance, outline.MinimumRadius, outline.MaximumRadius,
            arcs.Length, arcs.Sum(arc => arc.Sweep), longest?.Sweep ?? 0, longest is null ? -1 : Role(longest.Role)];
    }

    private static IEnumerable<ToothOutlinePiece.Arc> OnCircle(ToothOutline outline, MasterSplineArc span) =>
        outline.ToothPieces.OfType<ToothOutlinePiece.Arc>().Where(arc => arc.Center == default && Math.Abs(arc.Radius - span.Radius) < 1e-9);

    private static double Role(ToothOutlineRole role) => role switch
    {
        ToothOutlineRole.Flank => 0,
        ToothOutlineRole.Tip => 1,
        ToothOutlineRole.Root => 2,
        ToothOutlineRole.Fillet => 3,
        _ => throw new ArgumentOutOfRangeException(nameof(role)),
    };

    private static async Task Refusal(Action action, MasterSplineRefusal reason)
    {
        var exception = await Assert.That(action).Throws<MasterSplineException>();
        await Assert.That(exception?.Reason).IsEqualTo(reason);
    }

    private static async Task Match(string key, double[] actual)
    {
        var expected = await SolidCoreReference.ReadObservations("master_splines", "TEDTOOLKIT_MASTER_SPLINES_REFERENCE");
        await SplineSpaceTests.Match(actual, expected[key], key);
    }
}
