// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the touching-joint recipe in SolidCore's solidcore-ops/src/plate_contact.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Dimensions and placement options for a laser-cut tab and slot joint.</summary>
/// <param name="Layout">The layout rule for each uninterrupted stretch.</param>
/// <param name="Width">The positive nominal tab width.</param>
/// <param name="EndDistance">The nonnegative distance kept clear at each stretch end.</param>
/// <param name="LongitudinalClearance">The nonnegative extra slot length per end.</param>
/// <param name="ThicknessClearance">The nonnegative extra slot width beside each tab face.</param>
/// <param name="MinimumLand">The material to retain between cuts and beside holes, greater than the contact tolerance.</param>
/// <param name="Protrusion">The signed distance the tab extends past the receiving plate's far face.</param>
/// <param name="Overshoot">The extra slot tool length past both receiving faces.</param>
/// <param name="TipChamfer">The nonnegative corner setback at each free tab tip.</param>
/// <param name="WidthVariation">The maximum nonnegative change from nominal width.</param>
/// <param name="Seed">The deterministic seed from which individual stretch seeds are derived.</param>
public sealed record TabSlotSpecification(TabSlotLayout Layout, double Width, double EndDistance, double LongitudinalClearance,
    double ThicknessClearance, double MinimumLand, double Protrusion = 0, double Overshoot = 0, double TipChamfer = 0,
    double WidthVariation = 0, ulong Seed = 0);

/// <summary>The paired outlines and checks for one proposed tab and slot.</summary>
/// <param name="Placement">The tab's longitudinal start and width.</param>
/// <param name="SlotOutline">The slot outline in the receiving contact frame.</param>
/// <param name="TabOutline">The tab outline in its longitudinal-depth coordinates, when a positive-length tab is possible.</param>
/// <param name="SlotFit">The result of checking the receiving face's outer boundary and holes.</param>
/// <param name="FarSide">The thickness or refusal under the slot footprint.</param>
public sealed record TabSlotJointTab(TabPlacement Placement, PlanarProfileRegion SlotOutline,
    PlanarProfileRegion? TabOutline, TabSlotFitResult SlotFit, PlateFarSideResult FarSide)
{
    /// <summary>Whether both tools can be applied for this tab.</summary>
    public bool CanApply => TabOutline is not null && SlotFit.Fit == TabSlotFit.Fits && FarSide.Kind == PlateFarSideKind.Flat;
}

/// <summary>The proposed tabs of one contact stretch, or its layout refusal.</summary>
/// <param name="Stretch">The span along the run of the strip.</param>
/// <param name="Tabs">The proposed tabs in increasing longitudinal order.</param>
/// <param name="Skip">The reason this stretch received no tabs, if one was given.</param>
public sealed record TabSlotJointStretch(ParameterInterval Stretch, ImmutableArray<TabSlotJointTab> Tabs, TabStretchSkip? Skip);

/// <summary>The tab and slot plan for two solid plates with an admissible contact.</summary>
/// <param name="Contact">The original contact geometry and receiving frame.</param>
/// <param name="Run">The strip's longitudinal direction in the receiving frame.</param>
/// <param name="Across">The strip's transverse limits, to the left of the run.</param>
/// <param name="Stretches">The proposed tabs and refusal details by stretch.</param>
public sealed record TabSlotJointPlan(PlateTouchContact Contact, Vector2d Run, ParameterInterval Across,
    ImmutableArray<TabSlotJointStretch> Stretches)
{
    /// <summary>Whether the plan uses the tab plate after trimming an overlap at the receiving plane.</summary>
    public bool IsTrimmedOverlap { get; init; }
}

/// <summary>The closed plates after applying a tab and slot plan.</summary>
/// <param name="TabPlate">The original tab plate with accepted tabs joined.</param>
/// <param name="ReceivingPlate">The original receiving plate with accepted slots cut.</param>
/// <param name="Plan">The plan used for both sets of tools.</param>
public sealed record TabSlotJointCut(Brep TabPlate, Brep ReceivingPlate, TabSlotJointPlan Plan);

public sealed partial class Brep
{
    /// <summary>Plans a tab and slot joint at a touching interface or an admissible overlap.</summary>
    /// <param name="receiving">The receiving solid.</param>
    /// <param name="plane">The outward oriented receiving plane.</param>
    /// <param name="specification">The layout, clearance and tool dimensions.</param>
    /// <param name="tolerance">The positive finite model-space contact tolerance.</param>
    /// <param name="plan">The joint plan on success, including skipped tabs.</param>
    /// <param name="cancellationToken">Cancels the contact, planning and far-side reads.</param>
    /// <returns>True when the contact has positive area and the tab plate has a unique thickness.</returns>
    /// <exception cref="ArgumentNullException">The receiving solid or specification is null.</exception>
    /// <exception cref="ArgumentException">The plane, tolerance or specification is invalid.</exception>
    /// <exception cref="NotSupportedException">The required contact profiles cannot be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryPlanTabSlotJoint(Brep receiving, Plane3d plane, TabSlotSpecification specification, double tolerance,
        [NotNullWhen(true)] out TabSlotJointPlan? plan, CancellationToken cancellationToken = default) =>
        TryPrepareTabSlotJoint(receiving, plane, specification, tolerance, out plan, out _, out _, cancellationToken);

    internal bool TryPrepareTabSlotJoint(Brep receiving, Plane3d plane, TabSlotSpecification specification, double tolerance,
        [NotNullWhen(true)] out TabSlotJointPlan? plan, [NotNullWhen(true)] out Brep? tabBase,
        out PlatePairResult pair, CancellationToken cancellationToken, bool measureMiss = false)
    {
        ArgumentNullException.ThrowIfNull(specification);
        ArgumentNullException.ThrowIfNull(specification.Layout);
        ValidateTabSlotDimensions(specification, tolerance);
        plan = null;
        tabBase = null;
        pair = ReadPlatePair(receiving, plane, tolerance, measureMiss, out var retained, cancellationToken);
        if (!pair.CanJoin || pair.Contact is not { Thickness.Faces: { } thickness } contact)
            return false;
        var run = PlateContactQueries.GetStripRun(contact.Frame, thickness.Lower);
        var band = PlateContactQueries.GetStripBand(contact.Strip, run, tolerance);
        var stretches = PlateContactQueries.GetStripStretches(band.Along, band.Defects.AsSpan(), tolerance);
        var minimumGap = TabSlotPlanner.GetMinimumLaserGap(specification.LongitudinalClearance, specification.MinimumLand);
        var fallbackDepth = receiving.ReadPlateFarFaces(plane, contact.Frame, tolerance, cancellationToken)
            .Select(face => -(double?)face.Top).Min();
        var result = ImmutableArray.CreateBuilder<TabSlotJointStretch>(stretches.Length);
        for (var index = 0; index < stretches.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var stretch = stretches[index];
            var layout = TabSlotPlanner.Plan(stretch, specification.Layout, specification.Width,
                specification.EndDistance, minimumGap, specification.WidthVariation,
                TabSlotPlanner.GetStretchSeed(specification.Seed, (ulong)index));
            var entries = ImmutableArray.CreateBuilder<TabSlotJointTab>(layout.Tabs.Length);
            foreach (var placement in layout.Tabs)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var outline = TabSlotPlanner.CreateSlotOutline(placement, band.Across, specification.LongitudinalClearance,
                    specification.ThicknessClearance, run);
                var fit = new TabSlotFitResult(TabSlotFit.AtEdge);
                for (var i = 0; i < contact.ReceivingRegions.Length; i++)
                {
                    var tested = TabSlotPlanner.CheckSlot(outline, contact.ReceivingRegions[i], specification.MinimumLand,
                        tolerance, cancellationToken);
                    if (i == 0 || tested.Fit == TabSlotFit.Fits)
                        fit = tested;
                    if (tested.Fit == TabSlotFit.Fits)
                        break;
                }
                var farSide = receiving.GetSlotFarSide(plane, outline.Outer, tolerance, cancellationToken);
                PlanarProfileRegion? tabOutline = null;
                if ((farSide.Thickness ?? fallbackDepth) is { } depth)
                    TabSlotPlanner.TryCreateTabOutline(placement, depth + specification.Protrusion, contact.SignedOffset,
                        out tabOutline, specification.TipChamfer);
                entries.Add(new(placement, outline, tabOutline, fit, farSide));
            }
            result.Add(new(stretch, entries.MoveToImmutable(), layout.Skip));
        }
        plan = new(contact, run, band.Across, result.MoveToImmutable()) { IsTrimmedOverlap = !ReferenceEquals(retained, this) };
        tabBase = retained;
        return true;
    }

    /// <summary>Plans and applies the tabs and slots for one touching or overlapping joint.</summary>
    /// <param name="receiving">The receiving solid.</param>
    /// <param name="plane">The outward receiving plane.</param>
    /// <param name="specification">The layout, clearance and tool dimensions.</param>
    /// <param name="tolerance">The positive finite model-space contact and Boolean tolerance.</param>
    /// <param name="result">The two closed solids and their plan on success.</param>
    /// <param name="cancellationToken">Cancels the plan and Boolean operations.</param>
    /// <returns>True when a joint can be planned and its eligible cuts are applied.</returns>
    /// <remarks>Both input snapshots are immutable. A proposed tab is applied only when its slot and far-side checks pass
    /// and it has a nonempty outline. For an overlapping joint the tabs attach to the trimmed positive side.</remarks>
    /// <inheritdoc cref="TryPlanTabSlotJoint" path="/exception"/>
    /// <exception cref="InvalidOperationException">A tool operation could not create a closed material body.</exception>
    public bool TryCutTabSlotJoint(Brep receiving, Plane3d plane, TabSlotSpecification specification, double tolerance,
        [NotNullWhen(true)] out TabSlotJointCut? result, CancellationToken cancellationToken = default)
    {
        result = null;
        if (!TryPrepareTabSlotJoint(receiving, plane, specification, tolerance, out var plan, out var tabBase, out _, cancellationToken))
            return false;
        var tabs = tabBase;
        var slots = receiving;
        var originalTabComponents = tabBase.GetMaterialCensus().SolidCount;
        foreach (var stretch in plan.Stretches)
        foreach (var tab in stretch.Tabs)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!tab.CanApply)
                continue;
            var tabPrism = TabSlotPlanner.CreateTabSolid(tab.TabOutline!, plane, plan.Run, plan.Across);
            var slotPrism = TabSlotPlanner.CreateSlotCutter(tab.SlotOutline, plane, tab.FarSide.Thickness!.Value,
                specification.Overshoot);
            tabs = Boolean(tabs, tabPrism, BrepBooleanOperation.Union, tolerance, cancellationToken);
            slots = Boolean(slots, slotPrism, BrepBooleanOperation.Difference, tolerance, cancellationToken);
            if (!tabs.IsManifoldSolid || tabs.GetMaterialCensus().SolidCount > originalTabComponents || !slots.IsManifoldSolid)
                throw new InvalidOperationException("The tab or slot operation did not retain a closed material body.");
        }
        result = new(tabs, slots, plan);
        return true;
    }

    private static void ValidateTabSlotDimensions(TabSlotSpecification specification, double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(specification.MinimumLand > tolerance && double.IsFinite(specification.MinimumLand) &&
              specification.Width > 0 && double.IsFinite(specification.Width) && double.IsFinite(specification.Protrusion)))
            throw new ArgumentOutOfRangeException(nameof(specification));
        ReadOnlySpan<double> nonnegative = [specification.EndDistance, specification.LongitudinalClearance,
            specification.ThicknessClearance, specification.Overshoot, specification.TipChamfer, specification.WidthVariation];
        foreach (var value in nonnegative)
            if (!(value >= 0 && double.IsFinite(value)))
                throw new ArgumentOutOfRangeException(nameof(specification));
    }
}
