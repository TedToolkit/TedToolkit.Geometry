// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts aggregate catalogue enumeration and ISO pipe mates from solidcore/src/threads/catalogue.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A listed designation and its aggregate geometry used for size lookup.</summary>
/// <param name="Item">The catalogue item that contains the size.</param>
/// <param name="Designation">The canonical designation of the family.</param>
/// <param name="MajorDiameterMillimetres">The major dimension used by the aggregate catalogue, in millimetres.</param>
/// <param name="PitchMillimetres">The axial pitch used by the aggregate catalogue, in millimetres.</param>
/// <param name="SupportsExternal">Whether the listed size can be used on the external side.</param>
/// <param name="SupportsInternal">Whether the listed size can be used on the internal side.</param>
public readonly record struct ThreadCatalogueEntry(ThreadCatalogueItem Item, string Designation, double MajorDiameterMillimetres,
    double PitchMillimetres, bool SupportsExternal = true, bool SupportsInternal = true);

public static partial class ThreadCatalogue
{
    private const double InchToMillimetres = 25.4;

    private static readonly ImmutableArray<UnifiedThreadSeries> ConstantPitchSeries =
        [UnifiedThreadSeries.Un4, UnifiedThreadSeries.Un6, UnifiedThreadSeries.Un8, UnifiedThreadSeries.Un12,
         UnifiedThreadSeries.Un16, UnifiedThreadSeries.Un20, UnifiedThreadSeries.Un28, UnifiedThreadSeries.Un32];

    private static readonly ImmutableArray<Lazy<ImmutableArray<ThreadCatalogueEntry>>> Entries =
        [.. Enum.GetValues<ThreadCatalogueItem>().Select(item => new Lazy<ImmutableArray<ThreadCatalogueEntry>>(() => BuildEntries(item)))];

    /// <summary>Gets every listed size for the item in increasing major diameter and, at equal diameters, decreasing pitch.</summary>
    public static ImmutableArray<ThreadCatalogueEntry> GetEntries(ThreadCatalogueItem item) => (uint)item < Entries.Length
        ? Entries[(int)item].Value : throw new ArgumentOutOfRangeException(nameof(item), item, "The thread catalogue item is unrecognized.");

    /// <summary>Gets the entries the item supplies on a side. For BSPT, each R size supplies Rc then Rp on the internal side.</summary>
    public static ImmutableArray<ThreadCatalogueEntry> GetEntries(ThreadCatalogueItem item, ThreadSide side)
    {
        var entries = GetEntries(item);
        return side switch
        {
            ThreadSide.External => [.. entries.Where(entry => entry.SupportsExternal)],
            ThreadSide.Internal when item == ThreadCatalogueItem.BsptR => [.. entries.SelectMany(GetIsoMates)],
            ThreadSide.Internal => [.. entries.Where(entry => entry.SupportsInternal)],
            _ => throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized."),
        };
    }

    private static ImmutableArray<ThreadCatalogueEntry> BuildEntries(ThreadCatalogueItem item)
    {
        IEnumerable<ThreadCatalogueEntry> entries = item switch
        {
            ThreadCatalogueItem.IsoMetricCoarse => Metric(item, MetricThreadSeries.Coarse),
            ThreadCatalogueItem.IsoMetricFine => Metric(item, MetricThreadSeries.Fine),
            ThreadCatalogueItem.Mj => Metric(item, MetricThreadSeries.MjFastener).Concat(Metric(item, MetricThreadSeries.MjScrew)),
            ThreadCatalogueItem.Unc => UnifiedEntries(item, UnifiedThreadSeries.Unc),
            ThreadCatalogueItem.Unf => UnifiedEntries(item, UnifiedThreadSeries.Unf),
            ThreadCatalogueItem.Unef => UnifiedEntries(item, UnifiedThreadSeries.Unef),
            ThreadCatalogueItem.Uns => UnifiedEntries(item, UnifiedThreadSeries.Uns),
            ThreadCatalogueItem.UnConstantPitch => ConstantPitchSeries.SelectMany(series => UnifiedEntries(item, series)),
            ThreadCatalogueItem.Unj => Enum.GetValues<UnjThreadSeries>().SelectMany(series => UnjThreadCatalogue.GetSizes(series)).Select(
                size => Inches(item, size.ToString(), size.Nominal.Inches, 1.0 / size.Tpi.Value)),
            ThreadCatalogueItem.Npt => American(item, AmericanPipeThreadSeries.Npt),
            ThreadCatalogueItem.Nptf => American(item, AmericanPipeThreadSeries.Nptf),
            ThreadCatalogueItem.Npsm => American(item, AmericanPipeThreadSeries.Npsm),
            ThreadCatalogueItem.Npsl => American(item, AmericanPipeThreadSeries.Npsl),
            ThreadCatalogueItem.Npsh => HoseThreadCatalogue.GetSizes(HoseThreadSeries.Npsh).Select(size =>
            {
                var basic = size.GetBasicDimensions();
                return Inches(item, size.ToString(), basic.Nipple.Major, basic.Pitch);
            }),
            ThreadCatalogueItem.BsppG => IsoPipeThreadCatalogue.GetSizes(IsoPipeThreadSeries.G).Select(size => Iso(item, size)),
            ThreadCatalogueItem.BsptR => IsoPipeThreadCatalogue.GetSizes(IsoPipeThreadSeries.R).Select(size => Iso(item, size)),
            ThreadCatalogueItem.Pg => PgThreadCatalogue.GetSizes().Select(size => new ThreadCatalogueEntry(item, size.ToString(), size.DiameterMillimetres, size.PitchMillimetres)),
            ThreadCatalogueItem.Acme => Acme(item, AcmeThreadSeries.GeneralPurpose),
            ThreadCatalogueItem.StubAcme => Acme(item, AcmeThreadSeries.Stub),
            ThreadCatalogueItem.Trapezoidal => TrapezoidalThreadCatalogue.GetSizes().Select(size =>
            {
                var classes = size.GetAvailableClasses();
                return new ThreadCatalogueEntry(item, size.ToString(), size.DiameterMillimetres, size.Pitch.Millimetres,
                    Supports(classes, ThreadSide.External, TrapezoidalThreadClasses.GetSide), Supports(classes, ThreadSide.Internal, TrapezoidalThreadClasses.GetSide));
            }),
            ThreadCatalogueItem.Square => SquareThreadCatalogue.GetSizes().Select(size => new ThreadCatalogueEntry(item, size.ToString(), size.DiameterMillimetres, size.Pitch.Millimetres)),
            ThreadCatalogueItem.ButtressMetric => ButtressThreadCatalogue.GetSizes(ButtressThreadSeries.Metric).Select(size =>
                new ThreadCatalogueEntry(item, size.ToString(), size.MajorDiameter, size.MetricPitch!.Value.Millimetres)),
            ThreadCatalogueItem.ButtressInch => ButtressThreadCatalogue.GetSizes(ButtressThreadSeries.Inch).Select(size =>
                Inches(item, size.ToString(), size.MajorDiameter, 1.0 / size.ThreadsPerInch!.Value.Value)),
            ThreadCatalogueItem.WhitworthBsw => Whitworth(item, WhitworthThreadSeries.Bsw),
            ThreadCatalogueItem.WhitworthBsf => Whitworth(item, WhitworthThreadSeries.Bsf),
            ThreadCatalogueItem.Ba => Whitworth(item, WhitworthThreadSeries.Ba),
            ThreadCatalogueItem.Knuckle => KnuckleThreadCatalogue.GetAggregateCatalogueSizes().Select(size =>
                new ThreadCatalogueEntry(item, size.ToString(), size.DiameterMillimetres, size.PitchMillimetres)),
            ThreadCatalogueItem.StiInch => new[] { StiThreadSeries.InchCoarse, StiThreadSeries.InchFine, StiThreadSeries.InchOther }.SelectMany(
                series => StiThreadCatalogue.GetSizes(series)).Select(size => Inches(item, size.ToString(), size.GetBasicDimensions().MajorDiameter, size.Pitch) with { SupportsExternal = false }),
            ThreadCatalogueItem.StiMetric => new[] { StiThreadSeries.MetricCoarse, StiThreadSeries.MetricFine }.SelectMany(series => StiThreadCatalogue.GetSizes(series)).Select(
                size => new ThreadCatalogueEntry(item, size.ToString(), size.GetBasicDimensions().MajorDiameter, size.Pitch)),
            ThreadCatalogueItem.Custom => [],
            _ => throw new ArgumentOutOfRangeException(nameof(item), item, "The thread catalogue item is unrecognized."),
        };
        return [.. entries.OrderBy(entry => entry.MajorDiameterMillimetres).ThenByDescending(entry => entry.PitchMillimetres)];
    }

    private static IEnumerable<ThreadCatalogueEntry> Metric(ThreadCatalogueItem item, MetricThreadSeries series) => MetricThreadCatalogue.GetSizes(series).Select(
        size => new ThreadCatalogueEntry(item, size.ToString(), size.MajorDiameter, size.Pitch));

    private static IEnumerable<ThreadCatalogueEntry> UnifiedEntries(ThreadCatalogueItem item, UnifiedThreadSeries series) => UnifiedThreadCatalogue.GetSizes(series).Select(
        size => Inches(item, size.ToString(), size.Nominal.Inches, 1.0 / size.Tpi.Value));

    private static IEnumerable<ThreadCatalogueEntry> American(ThreadCatalogueItem item, AmericanPipeThreadSeries series) => AmericanPipeThreadCatalogue.GetSizes(series).Select(size =>
    {
        var major = series switch
        {
            AmericanPipeThreadSeries.Npsm => size.GetClassLimits(AmericanPipeThreadClass.A2).Diameters.Major.Maximum!.Value,
            AmericanPipeThreadSeries.Npsl => size.GetClassLimits(AmericanPipeThreadClass.External).Diameters.Major.Maximum!.Value,
            _ => size.GetBasicDimensions().OutsideDiameter,
        };
        return Inches(item, size.ToString(), major, 1.0 / size.ThreadsPerInch);
    });

    private static IEnumerable<ThreadCatalogueEntry> Acme(ThreadCatalogueItem item, AcmeThreadSeries series) => AcmeThreadCatalogue.GetSizes(series).Select(size =>
        Inches(item, size.ToString(), size.Nominal.Inches, 1.0 / size.ThreadsPerInch));

    private static IEnumerable<ThreadCatalogueEntry> Whitworth(ThreadCatalogueItem item, WhitworthThreadSeries series) => WhitworthThreadCatalogue.GetSizes(series).Select(size =>
    {
        var basic = size.GetBasicDimensions();
        return series == WhitworthThreadSeries.Ba ? new ThreadCatalogueEntry(item, size.ToString(), basic.MajorDiameter, basic.Pitch) :
            Inches(item, size.ToString(), basic.MajorDiameter, basic.Pitch);
    });

    private static IEnumerable<ThreadCatalogueEntry> GetIsoMates(ThreadCatalogueEntry outside)
    {
        if (!IsoPipeThreadCatalogue.TryParseDesignation(outside.Designation, out var external) ||
            !IsoPipeThreadCatalogue.TryFind(IsoPipeThreadSeries.Rc, external.NominalSize, out var rc) ||
            !IsoPipeThreadCatalogue.TryFind(IsoPipeThreadSeries.Rp, external.NominalSize, out var rp))
            throw new InvalidOperationException("A listed ISO 7-1 pipe size has no matching internal thread.");
        yield return Iso(outside.Item, rc);
        yield return Iso(outside.Item, rp);
    }

    private static ThreadCatalogueEntry Iso(ThreadCatalogueItem item, IsoPipeThreadSize size)
    {
        var basic = size.GetBasicDimensions();
        return new(item, size.ToString(), basic.MajorDiameter, basic.ExactPitch, size.Series is IsoPipeThreadSeries.G or IsoPipeThreadSeries.R,
            size.Series != IsoPipeThreadSeries.R);
    }

    private static ThreadCatalogueEntry Inches(ThreadCatalogueItem item, string name, double inches, double pitchInches) =>
        new(item, name, inches * InchToMillimetres, pitchInches * InchToMillimetres);

    private static bool Supports<T>(ImmutableArray<T> classes, ThreadSide side, Func<T, ThreadSide> getSide) =>
        classes.IsEmpty || classes.Any(toleranceClass => getSide(toleranceClass) == side);
}
