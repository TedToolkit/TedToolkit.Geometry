// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts taper gauging and drill ranges from solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

/// <summary>The ISO or American gauge results for a taper pipe designation.</summary>
public readonly record struct ThreadCatalogueTaperGauge
{
    internal ThreadCatalogueTaperGauge(IsoPipeThreadGauge gauge) => Iso = gauge;
    internal ThreadCatalogueTaperGauge(AmericanPipeThreadGauge gauge) => American = gauge;

    /// <summary>The gauge data for an ISO 7-1 R or Rc thread.</summary>
    public IsoPipeThreadGauge? Iso { get; }

    /// <summary>The gauge data for an NPT or NPTF thread.</summary>
    public AmericanPipeThreadGauge? American { get; }
}

public static partial class ThreadCatalogue
{
    /// <summary>Gets the taper gauge tolerances for the designated pipe thread and class side.</summary>
    public static bool TryGetTaperGauge(string? designation, ThreadCatalogueClass toleranceClass, out ThreadCatalogueTaperGauge gauge)
    {
        gauge = default;
        if (!TryReadDesignation(designation, out var reading) || !GetPipeClasses(reading.Thread).Contains(toleranceClass))
            return false;

        var name = reading.Thread.Designation;
        if (IsoPipeThreadCatalogue.TryParseDesignation(name, out var iso) && iso.IsTapered)
        {
            gauge = new(iso.GetGauge());
            return true;
        }
        if (AmericanPipeThreadCatalogue.TryParseDesignation(name, out var american) && american.IsTapered)
        {
            gauge = new(american.GetGauge(toleranceClass.Side));
            return true;
        }
        return false;
    }

    /// <summary>Gets the range of acceptable drill diameters for a designation, in millimetres.</summary>
    /// <param name="designation">The thread designation.</param>
    /// <param name="range">The minimum and maximum drill diameters in millimetres.</param>
    /// <param name="toleranceClass">The optional internal tolerance class. An omitted class uses the basic profile and default drill.</param>
    public static bool TryGetTapDrillRange(string? designation, out (double Minimum, double Maximum) range, ThreadCatalogueClass? toleranceClass = null)
    {
        range = default;
        if (toleranceClass is { Side: not ThreadSide.Internal } || !TryReadDesignation(designation, out var reading))
            return false;
        var thread = reading.Thread;
        var family = GetItem(thread.Item).Family;
        if (family is ThreadCatalogueFamily.Pipe or ThreadCatalogueFamily.Hose)
            return TryGetPipeTapDrillRange(reading, toleranceClass, out range);

        if (toleranceClass is { } selected)
        {
            if (!TryGetClassLimits(designation, selected, out var classLimits))
                return false;
            if (classLimits.LimitsMillimetres.Minor is { Minimum: { } least, Maximum: { } most })
            {
                range = (least, most);
                return true;
            }
        }
        if (!TryGetBasicDimensions(thread, out var dimensions) || !TryGetDefaultTapDrill(thread, dimensions, out var drill))
            return false;
        var basic = dimensions.ToMillimetres();
        var minor = basic.InternalMinorDiameter ?? (TryGetSpan(thread, basic, ThreadSide.Internal, out var span) ? 2 * span.Inner : drill);
        range = (Math.Min(minor, drill), Math.Max(minor, drill));
        return true;
    }

    private static bool TryGetPipeTapDrillRange(ThreadDesignationReading reading, ThreadCatalogueClass? toleranceClass,
        out (double Minimum, double Maximum) range)
    {
        range = default;
        if (toleranceClass is { } selected && !GetClasses(reading).Contains(selected))
            return false;
        var name = reading.Thread.Designation;
        PipeTapDrillRange fit;
        if (IsoPipeThreadCatalogue.TryParseDesignation(name, out var iso))
        {
            fit = PipeThreadTapDrills.GetRange(iso, toleranceClass.HasValue ? IsoPipeThreadClass.Internal : null);
        }
        else if (AmericanPipeThreadCatalogue.TryParseDesignation(name, out var american))
        {
            var tolerance = american.Series == AmericanPipeThreadSeries.Npsm ? AmericanPipeThreadClass.B2 : AmericanPipeThreadClass.Internal;
            fit = PipeThreadTapDrills.GetRange(american, toleranceClass.HasValue ? tolerance : null);
        }
        else if (HoseThreadCatalogue.TryParseDesignation(name, out var hose))
        {
            fit = PipeThreadTapDrills.GetRange(hose, toleranceClass?.Side);
        }
        else
            return false;
        range = (fit.MinimumMillimetres, fit.MaximumMillimetres);
        return true;
    }
}
