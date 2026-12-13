// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts aggregate class limits from solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

/// <summary>The reference support for a thread class limit.</summary>
public enum ThreadLimitProvenance
{
    /// <summary>The size and class occur in the handbook's tables.</summary>
    HandbookTable,
    /// <summary>The limits follow the handbook's construction.</summary>
    HandbookConstruction,
    /// <summary>The size and class occur in the specification's tables.</summary>
    SpecificationTable,
    /// <summary>The limits follow the specification's construction.</summary>
    SpecificationConstruction,
    /// <summary>The tolerance is printed in the inch buttress table.</summary>
    Table,
    /// <summary>The tolerance follows the inch buttress formula.</summary>
    Formula,
    /// <summary>The deviation and tolerances are supported by the standard.</summary>
    Standard,
    /// <summary>Two publishers give the pitch diameter tolerance.</summary>
    TwoPublishers,
    /// <summary>A reference page gives the pitch diameter tolerance.</summary>
    ReferencePage,
}

/// <summary>The supplied size limits of a tolerance class in the standard unit and in millimetres.</summary>
/// <param name="Class">The class whose limits were computed.</param>
/// <param name="Unit">The unit of the standard's published limits.</param>
/// <param name="Limits">The diameter bounds in the standard unit.</param>
/// <param name="LimitsMillimetres">The diameter bounds in millimetres, rounded as the handbook prints them for an inch standard.</param>
/// <param name="Provenance">The evidence basis where the thread family reports it.</param>
public readonly record struct ThreadCatalogueClassLimits(ThreadCatalogueClass Class, ThreadCatalogueUnit Unit, ThreadSizeLimits Limits,
    ThreadSizeLimits LimitsMillimetres, ThreadLimitProvenance? Provenance = null);

public static partial class ThreadCatalogue
{
    /// <summary>Gets the size limits of a designation in a class for the requested side.</summary>
    /// <remarks>Use the canonical class name. A listed ISO metric thread also accepts an applicable nonrecommended ISO 965 class.</remarks>
    public static bool TryGetClassLimits(string? designation, ThreadCatalogueClass toleranceClass, out ThreadCatalogueClassLimits classLimits)
    {
        classLimits = default;
        if (toleranceClass.Side is not (ThreadSide.External or ThreadSide.Internal) || string.IsNullOrWhiteSpace(toleranceClass.Name) ||
            !TryReadDesignation(designation, out var reading))
            return false;
        var thread = reading.Thread;
        var acceptsMetricClass = reading.IsListed && thread.Item is ThreadCatalogueItem.IsoMetricCoarse or ThreadCatalogueItem.IsoMetricFine;
        if ((!acceptsMetricClass && !GetClasses(reading).Contains(toleranceClass)) ||
            !TryCalculateClassLimits(thread, toleranceClass, out var calculated, reading.IsSpecialButtress) ||
            calculated.Limits.GetIssue() != ThreadSizeLimitIssue.None)
            return false;

        var unit = GetItem(thread.Item).Unit;
        var limits = calculated.Limits;
        var millimetres = limits;
        if (unit == ThreadCatalogueUnit.Inch && (!limits.TryConvertInchesToMillimetres(out millimetres) || millimetres.GetIssue() != ThreadSizeLimitIssue.None))
            return false;
        classLimits = new(toleranceClass, unit, limits, millimetres, calculated.Provenance);
        return true;
    }

    private static bool TryCalculateClassLimits(ThreadCatalogueEntry thread, ThreadCatalogueClass toleranceClass,
        out (ThreadSizeLimits Limits, ThreadLimitProvenance? Provenance) limits, bool specialButtress = false)
    {
        try
        {
            var calculated = CalculateClassLimits(thread, toleranceClass, specialButtress);
            limits = calculated.GetValueOrDefault();
            return calculated.HasValue;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException or KeyNotFoundException)
        {
            limits = default;
            return false;
        }
    }

    private static (ThreadSizeLimits Limits, ThreadLimitProvenance? Provenance)? CalculateClassLimits(
        ThreadCatalogueEntry thread, ThreadCatalogueClass toleranceClass, bool specialButtress)
    {
        var info = GetItem(thread.Item);
        var scale = info.Unit == ThreadCatalogueUnit.Inch ? InchToMillimetres : 1;
        var major = thread.MajorDiameterMillimetres / scale;
        var pitch = thread.PitchMillimetres / scale;
        var count = InchToMillimetres / thread.PitchMillimetres;
        var name = toleranceClass.Name;
        var side = toleranceClass.Side;

        switch (info.Family)
        {
            case ThreadCatalogueFamily.Metric when MetricThreadToleranceClass.TryParse(name, out var metric) && metric.Side == side:
                var form = thread.Item == ThreadCatalogueItem.Mj ? MetricThreadForm.Mj : MetricThreadForm.M;
                var metricLimits = MetricThreadGeometry.GetClassLimits(form, major, pitch, metric);
                var evidence = metricLimits.Standing switch
                {
                    IsoMetricThreadToleranceStanding.Standard => ThreadLimitProvenance.Standard,
                    IsoMetricThreadToleranceStanding.TwoPublishers => ThreadLimitProvenance.TwoPublishers,
                    IsoMetricThreadToleranceStanding.ReferencePage => ThreadLimitProvenance.ReferencePage,
                    _ => (ThreadLimitProvenance?)null,
                };
                return (metricLimits.Diameters, evidence);
            case ThreadCatalogueFamily.Unified when UnifiedThreadClasses.TryParse(name, out var unifiedClass):
                var unifiedLimits = UnifiedThreadCatalogue.TryParseDesignation(thread.Designation, out var unified)
                    ? unified.GetClassLimits(unifiedClass) : UnifiedThreadGeometry.GetClassLimits(major, count, UnifiedThreadSeries.Uns, unifiedClass);
                return (unifiedLimits.Limits, unifiedLimits.IsHandbookRow ? ThreadLimitProvenance.HandbookTable : ThreadLimitProvenance.HandbookConstruction);
            case ThreadCatalogueFamily.Unj when UnjThreadCatalogue.TryParseDesignation(thread.Designation, out var unj):
                var unjLimits = unj.GetClassLimits(side == ThreadSide.External ? UnjThreadClass.A3 : UnjThreadClass.B3);
                return (unjLimits.Limits, unjLimits.IsSpecificationRow ? ThreadLimitProvenance.SpecificationTable : ThreadLimitProvenance.SpecificationConstruction);
            case ThreadCatalogueFamily.Pipe when IsoPipeThreadCatalogue.TryParseDesignation(thread.Designation, out var iso) &&
                                                 IsoPipeThreadGeometry.TryParseClass(name, out var isoClass) && iso.Series is IsoPipeThreadSeries.G or IsoPipeThreadSeries.Rp:
                return (iso.GetClassLimits(isoClass).Diameters, null);
            case ThreadCatalogueFamily.Pipe when AmericanPipeThreadCatalogue.TryParseDesignation(thread.Designation, out var american) &&
                                                 AmericanPipeThreadGeometry.TryParseClass(name, out var americanClass) &&
                                                 american.Series is AmericanPipeThreadSeries.Npsm or AmericanPipeThreadSeries.Npsl:
                return (american.GetClassLimits(americanClass).Diameters, null);
            case ThreadCatalogueFamily.Hose when HoseThreadCatalogue.TryParseDesignation(thread.Designation, out var hose):
                var hoseLimits = hose.GetClassLimits(side);
                return (hoseLimits.Diameters, hoseLimits.Source == HoseThreadLimitSource.HandbookTable
                    ? ThreadLimitProvenance.HandbookTable : ThreadLimitProvenance.HandbookConstruction);
            case ThreadCatalogueFamily.Acme when AcmeThreadClasses.TryParse(name, out var acmeClass):
                var series = thread.Item == ThreadCatalogueItem.StubAcme ? AcmeThreadSeries.Stub : AcmeThreadSeries.GeneralPurpose;
                return (AcmeThreadGeometry.GetClassLimits(series, major, count, acmeClass, side).Diameters, null);
            case ThreadCatalogueFamily.Buttress when ButtressThreadGeometry.TryParseClass(name, out var buttressClass):
                ButtressThreadClassLimits buttressLimits;
                if (specialButtress)
                    buttressLimits = ButtressThreadGeometry.GetInchClassLimits(major, count, buttressClass, side);
                else if (ButtressThreadCatalogue.TryParseDesignation(thread.Designation, out var buttress))
                    buttressLimits = buttress.GetClassLimits(buttressClass, side);
                else
                    return null;
                return (buttressLimits.Diameters, buttressLimits.Tolerances.IsFromTable ? ThreadLimitProvenance.Table : ThreadLimitProvenance.Formula);
            case ThreadCatalogueFamily.Trapezoidal when TrapezoidalThreadClasses.TryParse(name, out var trapezoidal):
                var trapezoidalLimits = TrapezoidalThreadGeometry.GetClassLimits(major, pitch, trapezoidal);
                return (trapezoidalLimits.Diameters, trapezoidalLimits.HasStandardEvidence ? ThreadLimitProvenance.Standard : ThreadLimitProvenance.ReferencePage);
            case ThreadCatalogueFamily.Sti when StiThreadCatalogue.TryParseDesignation(thread.Designation, out var insert):
                var stiLimits = insert.GetClassLimits(name == "2B" ? StiThreadClass.B2 : StiThreadClass.B3);
                return (stiLimits.Diameters, stiLimits.IsSpecificationRow ? ThreadLimitProvenance.SpecificationTable : ThreadLimitProvenance.SpecificationConstruction);
            case ThreadCatalogueFamily.Whitworth when WhitworthThreadCatalogue.TryParseDesignation(thread.Designation, out var whitworth):
                var fit = name switch
                {
                    "close (class 3)" => WhitworthThreadFit.Close,
                    "medium (class 2)" => WhitworthThreadFit.Medium,
                    "free (class 1 1/2)" => WhitworthThreadFit.Free,
                    _ => WhitworthThreadFit.Loose,
                };
                var whitworthLimits = whitworth.GetClassLimits(fit, side);
                return (whitworthLimits.Diameters, whitworthLimits.Source == WhitworthFitSource.HandbookTable
                    ? ThreadLimitProvenance.HandbookTable : ThreadLimitProvenance.HandbookConstruction);
            default:
                return null;
        }
    }
}
