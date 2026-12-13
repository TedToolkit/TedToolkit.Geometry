// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts span, drill-based fitting and size selection from solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

/// <summary>How a catalogue item picks a size for a measured hole.</summary>
public enum ThreadCatalogueFitRule
{
    /// <summary>Prefer a hole drawn at the basic major diameter, then use the nearest tap drill.</summary>
    Nominal,
    /// <summary>Use the nearest tap drill for every hole.</summary>
    DrillOnly,
}

public static partial class ThreadCatalogue
{
    private const double DrawnAtNominalTolerance = 1e-6;

    /// <summary>Gets the basic radial span on a thread side, in millimetres.</summary>
    public static bool TryGetSpan(string? designation, ThreadSide side, out (double Inner, double Outer) span)
    {
        CheckCatalogueSide(side);
        span = default;
        return TryReadDesignation(designation, out var reading) && TryGetSpan(reading.Thread, side, out span);
    }

    internal static bool TryGetSpan(ThreadCatalogueEntry entry, ThreadSide side, out (double Inner, double Outer) span)
    {
        span = default;
        return TryGetBasicDimensions(entry, out var dimensions) && TryGetSpan(entry, dimensions.ToMillimetres(), side, out span);
    }

    /// <summary>Gets the default diameter for drilling a hole before tapping the thread, in millimetres.</summary>
    public static bool TryGetDefaultTapDrill(string? designation, out double diameterMillimetres)
    {
        diameterMillimetres = default;
        return TryReadDesignation(designation, out var reading) && TryGetBasicDimensions(reading.Thread, out var dimensions) &&
            TryGetDefaultTapDrill(reading.Thread, dimensions, out diameterMillimetres);
    }

    /// <summary>Picks a listed size for a measured shaft or hole diameter, in millimetres.</summary>
    /// <remarks>The metric and Unified series can use other family sizes above the largest diameter of the requested item. Ties follow catalogue order.</remarks>
    public static bool TryFit(ThreadCatalogueItem item, double diameterMillimetres, ThreadSide side, ThreadCatalogueFitRule rule, out ThreadCatalogueEntry thread)
    {
        CheckCatalogueSide(side);
        if (rule is not (ThreadCatalogueFitRule.Nominal or ThreadCatalogueFitRule.DrillOnly))
            throw new ArgumentOutOfRangeException(nameof(rule), rule, "The fit rule is unrecognized.");
        return TryFit(item, diameterMillimetres, side, rule, additional: null, out thread);
    }

    /// <summary>Checks whether a measured shaft or hole can take the given thread.</summary>
    public static bool Fits(string? designation, double diameterMillimetres, ThreadSide side)
    {
        CheckCatalogueSide(side);
        return IsPositiveFinite(diameterMillimetres) && TryReadDesignation(designation, out var reading) &&
            TryCheckFit(reading.Thread, diameterMillimetres, side, requireInternalSpan: false, out var fits) && fits;
    }

    internal static bool TryCheckFit(ThreadCatalogueEntry entry, double diameterMillimetres, ThreadSide side, out bool fits) =>
        TryCheckFit(entry, diameterMillimetres, side, requireInternalSpan: true, out fits);

    private static bool TryCheckFit(ThreadCatalogueEntry entry, double diameterMillimetres, ThreadSide side,
        bool requireInternalSpan, out bool fits)
    {
        fits = false;
        // Once the designation has resolved, a nonlength is a completed negative fit result.
        if (!IsPositiveFinite(diameterMillimetres))
            return true;
        if (!TryGetBasicDimensions(entry, out var basic))
            return false;

        var dimensions = basic.ToMillimetres();
        bool within;
        if (side == ThreadSide.External)
            within = Math.Abs(diameterMillimetres - dimensions.MajorDiameter) <= dimensions.Pitch;
        else
        {
            var hasSpan = TryGetSpan(entry, dimensions, side, out var span);
            if (requireInternalSpan && !hasSpan)
                return false;
            within = hasSpan && diameterMillimetres >= 2 * span.Inner - dimensions.Pitch &&
                diameterMillimetres <= 2 * span.Outer + dimensions.Pitch;
        }
        fits = within || TryFit(entry.Item, diameterMillimetres, side, ThreadCatalogueFitRule.Nominal, entry, out var best) &&
            Math.Abs(best.MajorDiameterMillimetres - dimensions.MajorDiameter) <= MillimetreLookupTolerance;
        return true;
    }

    private static bool IsPositiveFinite(double value) => value > 0 && double.IsFinite(value);

    private static bool TryFit(ThreadCatalogueItem item, double diameter, ThreadSide side, ThreadCatalogueFitRule rule,
        ThreadCatalogueEntry? additional, out ThreadCatalogueEntry thread)
    {
        thread = default;
        if (!IsPositiveFinite(diameter))
            return false;

        var candidates = FitCandidates(item, diameter, side).ToList();
        if (additional is { } given && !candidates.Contains(given))
            candidates.Add(given);

        var smallest = double.PositiveInfinity;
        var largest = double.NegativeInfinity;
        var distance = double.PositiveInfinity;
        ThreadCatalogueEntry? nearest = null;
        ThreadCatalogueEntry? nominal = null;
        foreach (var candidate in candidates)
        {
            if (!TryGetBasicDimensions(candidate, out var basic))
                continue;
            var dimensions = basic.ToMillimetres();
            if (TryGetSpan(candidate, dimensions, side, out var span))
            {
                smallest = Math.Min(smallest, 2 * span.Inner);
                largest = Math.Max(largest, 2 * span.Outer);
            }

            var majorGap = Math.Abs(dimensions.MajorDiameter - diameter);
            var gap = majorGap;
            if (side == ThreadSide.Internal)
            {
                if (rule == ThreadCatalogueFitRule.Nominal && majorGap <= DrawnAtNominalTolerance)
                    nominal ??= candidate;
                if (!TryGetDefaultTapDrill(candidate, basic, out var drill))
                    continue;
                gap = Math.Abs(drill - diameter);
            }
            if (gap < distance)
            {
                nearest = candidate;
                distance = gap;
            }
        }
        if (diameter < smallest || diameter > largest || (nominal ?? nearest) is not { } best)
            return false;
        thread = best;
        return true;
    }

    private static IEnumerable<ThreadCatalogueEntry> FitCandidates(ThreadCatalogueItem item, double diameter, ThreadSide side)
    {
        var listed = GetEntries(item);
        var sized = GetEntries(item, side);
        if (item == ThreadCatalogueItem.BsptR && side == ThreadSide.Internal)
            sized = [.. sized.Where(entry => entry.Designation.StartsWith("Rc ", StringComparison.Ordinal))];
        foreach (var entry in sized)
            yield return entry;
        if (listed.IsEmpty || diameter <= listed[^1].MajorDiameterMillimetres || GetItem(item).SeriesFamily is not { } family)
            yield break;

        var candidates = Items.Where(info => info.SeriesFamily == family).SelectMany(info => GetEntries(info.Item, side))
            .Where(entry => entry.MajorDiameterMillimetres > listed[^1].MajorDiameterMillimetres)
            .OrderBy(entry => entry.MajorDiameterMillimetres).ThenByDescending(entry => entry.PitchMillimetres);
        double? previous = null;
        foreach (var entry in candidates)
        {
            if (previous is { } major && Math.Abs(entry.MajorDiameterMillimetres - major) < MillimetreLookupTolerance)
                continue;
            yield return entry;
            previous = entry.MajorDiameterMillimetres;
        }
    }

    private static bool TryGetSpan(ThreadCatalogueEntry entry, ThreadCatalogueBasicDimensions dimensions, ThreadSide side, out (double Inner, double Outer) span)
    {
        var minor = side == ThreadSide.External
            ? dimensions.ExternalMinorDiameter ?? dimensions.InternalMinorDiameter : dimensions.InternalMinorDiameter ?? dimensions.ExternalMinorDiameter;
        if (minor is { } inner)
        {
            var outer = side == ThreadSide.Internal ? dimensions.InternalMajorDiameter ?? dimensions.MajorDiameter : dimensions.MajorDiameter;
            span = (inner / 2, outer / 2);
            return true;
        }

        span = default;
        ThreadGroove groove;
        if (AmericanPipeThreadCatalogue.TryParseDesignation(entry.Designation, out var american))
            groove = american.GetGroove(side);
        else if (SquareThreadCatalogue.TryParseDesignation(entry.Designation, out var square))
            groove = square.GetGroove(side);
        else
            return false;

        span = side == ThreadSide.External ? (groove.RootRadius, groove.CrestRadius) : (groove.CrestRadius, groove.RootRadius);
        return true;
    }

    private static bool TryGetDefaultTapDrill(ThreadCatalogueEntry entry, ThreadCatalogueBasicDimensions dimensions, out double diameter)
    {
        diameter = default;
        switch (GetItem(entry.Item).Family)
        {
            case ThreadCatalogueFamily.Metric:
                diameter = MetricThreadGeometry.GetDefaultTapDrill(entry.Item == ThreadCatalogueItem.Mj ? MetricThreadForm.Mj : MetricThreadForm.M,
                    dimensions.MajorDiameter, dimensions.Pitch).Diameter;
                break;
            case ThreadCatalogueFamily.Unified when UnifiedThreadCatalogue.TryParseDesignation(entry.Designation, out var unified):
                diameter = UnifiedThreadTapDrills.GetDefaultDrill(unified.Nominal.Inches, unified.Tpi.Value, unified.Series).DiameterMillimetres;
                break;
            case ThreadCatalogueFamily.Pipe when IsoPipeThreadCatalogue.TryParseDesignation(entry.Designation, out var iso):
                diameter = PipeThreadTapDrills.GetDefault(iso).DiameterMillimetres;
                break;
            case ThreadCatalogueFamily.Pipe when AmericanPipeThreadCatalogue.TryParseDesignation(entry.Designation, out var pipe):
                diameter = PipeThreadTapDrills.GetDefault(pipe).DiameterMillimetres;
                break;
            case ThreadCatalogueFamily.Hose when HoseThreadCatalogue.TryParseDesignation(entry.Designation, out var hose):
                diameter = PipeThreadTapDrills.GetDefault(hose).DiameterMillimetres;
                break;
            case ThreadCatalogueFamily.Pg when PgThreadCatalogue.TryParseDesignation(entry.Designation, out var pg):
                diameter = pg.GetBasicDimensions().TapDrillDiameter;
                break;
            default:
                if (!TryGetSpan(entry, dimensions.ToMillimetres(), ThreadSide.Internal, out var span))
                    return false;
                diameter = Math.Round(2 * span.Inner * 1000, MidpointRounding.AwayFromZero) / 1000;
                break;
        }
        return double.IsFinite(diameter) && diameter > 0;
    }

    private static void CheckCatalogueSide(ThreadSide side)
    {
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
    }
}
