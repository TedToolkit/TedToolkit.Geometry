// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the item, family and form metadata in solidcore/src/threads/catalogue.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A group in the aggregate thread catalogue.</summary>
public enum ThreadCatalogueGroup
{
    /// <summary>Metric and unified fastener threads.</summary>
    Fastener,
    /// <summary>Pipe and sealing threads.</summary>
    Pipe,
    /// <summary>Power transmission and motion threads.</summary>
    Power,
    /// <summary>Speciality and legacy threads.</summary>
    Speciality,
    /// <summary>Caller-defined threads.</summary>
    Custom,
}

/// <summary>The geometric or standards family behind a catalogue item.</summary>
public enum ThreadCatalogueFamily
{
    /// <summary>Acme and Stub Acme power threads.</summary>
    Acme,
    /// <summary>Metric and inch buttress threads.</summary>
    Buttress,
    /// <summary>Caller-defined thread profiles.</summary>
    Custom,
    /// <summary>Hose coupling threads.</summary>
    Hose,
    /// <summary>Knuckle round threads.</summary>
    Knuckle,
    /// <summary>ISO metric and MJ threads.</summary>
    Metric,
    /// <summary>Pg steel conduit threads.</summary>
    Pg,
    /// <summary>American and ISO pipe threads.</summary>
    Pipe,
    /// <summary>Square threads.</summary>
    Square,
    /// <summary>Metric and inch screw-thread insert threads.</summary>
    Sti,
    /// <summary>ISO trapezoidal threads.</summary>
    Trapezoidal,
    /// <summary>Unified inch threads.</summary>
    Unified,
    /// <summary>UNJ inch threads.</summary>
    Unj,
    /// <summary>Whitworth and British Association threads.</summary>
    Whitworth,
}

/// <summary>A catalogue family whose related series share size fit and off-list rules.</summary>
public enum ThreadCatalogueSeriesFamily
{
    /// <summary>The coarse and fine ISO metric series.</summary>
    IsoMetric,
    /// <summary>The Unified series.</summary>
    Unified,
}

/// <summary>An item in the aggregate thread catalogue.</summary>
public enum ThreadCatalogueItem
{
    /// <summary>ISO metric coarse.</summary>
    IsoMetricCoarse,
    /// <summary>ISO metric fine.</summary>
    IsoMetricFine,
    /// <summary>Metric J.</summary>
    Mj,
    /// <summary>Unified coarse.</summary>
    Unc,
    /// <summary>Unified fine.</summary>
    Unf,
    /// <summary>Unified extra fine.</summary>
    Unef,
    /// <summary>Unified constant pitch.</summary>
    UnConstantPitch,
    /// <summary>Unified special sizes.</summary>
    Uns,
    /// <summary>Unified J.</summary>
    Unj,
    /// <summary>American tapered pipe.</summary>
    Npt,
    /// <summary>American dryseal tapered pipe.</summary>
    Nptf,
    /// <summary>American parallel mechanical pipe.</summary>
    Npsm,
    /// <summary>American parallel locknut pipe.</summary>
    Npsl,
    /// <summary>American hose couplings for standard pipe threads.</summary>
    Npsh,
    /// <summary>ISO 228-1 parallel pipe G.</summary>
    BsppG,
    /// <summary>ISO 7-1 external R and internal Rc or Rp.</summary>
    BsptR,
    /// <summary>Pg conduit threads.</summary>
    Pg,
    /// <summary>General purpose Acme.</summary>
    Acme,
    /// <summary>Stub Acme.</summary>
    StubAcme,
    /// <summary>ISO trapezoidal Tr.</summary>
    Trapezoidal,
    /// <summary>Square threads.</summary>
    Square,
    /// <summary>DIN 513 metric buttress.</summary>
    ButtressMetric,
    /// <summary>ANSI B1.9 inch buttress.</summary>
    ButtressInch,
    /// <summary>British Standard Whitworth.</summary>
    WhitworthBsw,
    /// <summary>British Standard Fine.</summary>
    WhitworthBsf,
    /// <summary>British Association.</summary>
    Ba,
    /// <summary>DIN 405 Rd knuckle threads.</summary>
    Knuckle,
    /// <summary>Inch screw-thread insert threads.</summary>
    StiInch,
    /// <summary>Metric screw-thread insert threads.</summary>
    StiMetric,
    /// <summary>Caller-defined threads.</summary>
    Custom,
}

/// <summary>The length unit used by a catalogue item's standard.</summary>
public enum ThreadCatalogueUnit
{
    /// <summary>Inches.</summary>
    Inch,
    /// <summary>Millimetres.</summary>
    Millimetre,
}

/// <summary>The nominal shape of a catalogue thread profile.</summary>
public enum ThreadCatalogueProfile
{
    /// <summary>A symmetric V profile with truncated crests or roots.</summary>
    V,
    /// <summary>A V profile rounded at the crest and root.</summary>
    RoundedV,
    /// <summary>A trapezoidal profile.</summary>
    Trapezoidal,
    /// <summary>An asymmetric buttress profile.</summary>
    Buttress,
    /// <summary>A round profile with arc crests and roots.</summary>
    Round,
    /// <summary>A square profile.</summary>
    Square,
}

/// <summary>The two flank inclinations measured from the radial direction, with the pressure flank first for buttress forms.</summary>
/// <param name="FirstDegrees">The first flank angle in degrees.</param>
/// <param name="SecondDegrees">The second flank angle in degrees.</param>
public readonly record struct ThreadCatalogueFlanks(double FirstDegrees, double SecondDegrees);

/// <summary>The nominal profile shape and taper, when supplied.</summary>
/// <param name="Profile">The basic shape of the profile.</param>
/// <param name="Flanks">The two flank angles, null if the source does not supply them.</param>
/// <param name="TaperOnDiameter">The diameter change per unit axial length, null for a parallel thread.</param>
public readonly record struct ThreadCatalogueForm(ThreadCatalogueProfile Profile, ThreadCatalogueFlanks? Flanks, double? TaperOnDiameter = null)
{
    /// <summary>The sum of the two flank angles in degrees, when both are supplied.</summary>
    public double? IncludedAngleDegrees => Flanks is { } angles ? angles.FirstDegrees + angles.SecondDegrees : null;

    /// <summary>The source profile name.</summary>
    public string ProfileName => Profile == ThreadCatalogueProfile.RoundedV ? "rounded V" :
        Profile == ThreadCatalogueProfile.V ? "V" : Profile.ToString().ToLowerInvariant();
}

/// <summary>The standard and fitting metadata of a catalogue item.</summary>
/// <param name="Item">The catalogue item identifier.</param>
/// <param name="Name">The catalogue's published item name.</param>
/// <param name="Group">The item's catalogue group.</param>
/// <param name="Family">The algorithm family that supplies the item.</param>
/// <param name="Unit">The item's standard unit.</param>
/// <param name="Form">The item's nominal form.</param>
/// <param name="SeriesFamily">The related series for shared rules, when applicable.</param>
/// <param name="SupportsOffListSizes">Whether the item permits an off-list size by its standard's rule.</param>
/// <param name="SupportsExternal">Whether the item supplies geometry on shafts, screws or nipples.</param>
/// <param name="SupportsInternal">Whether the item supplies geometry in holes, nuts or couplings.</param>
/// <param name="CountsThreadsPerInch">Whether the source's pitch input for the item is in threads per inch.</param>
/// <param name="UsesIso4753Tip">Whether the item uses the ISO 4753 chamfer depth convention.</param>
public readonly record struct ThreadCatalogueItemInfo(ThreadCatalogueItem Item, string Name, ThreadCatalogueGroup Group, ThreadCatalogueFamily Family,
    ThreadCatalogueUnit Unit, ThreadCatalogueForm Form, ThreadCatalogueSeriesFamily? SeriesFamily = null, bool SupportsOffListSizes = false,
    bool SupportsExternal = true, bool SupportsInternal = true, bool CountsThreadsPerInch = false, bool UsesIso4753Tip = false);

/// <summary>Exposes the aggregate catalogue's item groups, unit and nominal form metadata.</summary>
public static partial class ThreadCatalogue
{
    private const ThreadCatalogueUnit Mm = ThreadCatalogueUnit.Millimetre;
    private const ThreadCatalogueUnit Inch = ThreadCatalogueUnit.Inch;
    private const ThreadCatalogueGroup Fastener = ThreadCatalogueGroup.Fastener;
    private const ThreadCatalogueGroup Pipe = ThreadCatalogueGroup.Pipe;
    private const ThreadCatalogueGroup Power = ThreadCatalogueGroup.Power;
    private const ThreadCatalogueGroup Speciality = ThreadCatalogueGroup.Speciality;
    private static readonly ThreadCatalogueForm V60 = new(ThreadCatalogueProfile.V, new(30, 30));
    private static readonly ThreadCatalogueForm V55 = new(ThreadCatalogueProfile.RoundedV, new(27.5, 27.5));
    private static readonly ThreadCatalogueForm AcmeForm = new(ThreadCatalogueProfile.Trapezoidal, new(14.5, 14.5));

    private static readonly ImmutableArray<ThreadCatalogueItemInfo> Items =
    [
        new(ThreadCatalogueItem.IsoMetricCoarse, "ISO metric coarse (M)", Fastener, ThreadCatalogueFamily.Metric, Mm, V60, ThreadCatalogueSeriesFamily.IsoMetric, true, UsesIso4753Tip: true),
        new(ThreadCatalogueItem.IsoMetricFine, "ISO metric fine (M)", Fastener, ThreadCatalogueFamily.Metric, Mm, V60, ThreadCatalogueSeriesFamily.IsoMetric, true, UsesIso4753Tip: true),
        new(ThreadCatalogueItem.Mj, "MJ", Fastener, ThreadCatalogueFamily.Metric, Mm, V60, SupportsOffListSizes: true),
        Unified(ThreadCatalogueItem.Unc, "UNC"), Unified(ThreadCatalogueItem.Unf, "UNF"), Unified(ThreadCatalogueItem.Unef, "UNEF"),
        Unified(ThreadCatalogueItem.UnConstantPitch, "UN constant pitch"), Unified(ThreadCatalogueItem.Uns, "UNS special sizes", offList: true),
        new(ThreadCatalogueItem.Unj, "UNJ", Fastener, ThreadCatalogueFamily.Unj, Inch, V60, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.Npt, "NPT", Pipe, ThreadCatalogueFamily.Pipe, Inch, V60 with { TaperOnDiameter = IsoPipeThreadGeometry.DiameterTaper }, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.Nptf, "NPTF", Pipe, ThreadCatalogueFamily.Pipe, Inch, V60 with { TaperOnDiameter = IsoPipeThreadGeometry.DiameterTaper }, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.Npsm, "NPSM", Pipe, ThreadCatalogueFamily.Pipe, Inch, V60, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.Npsl, "NPSL", Pipe, ThreadCatalogueFamily.Pipe, Inch, V60, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.Npsh, "NPSH", Pipe, ThreadCatalogueFamily.Hose, Inch, V60, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.BsppG, "BSPP (G)", Pipe, ThreadCatalogueFamily.Pipe, Mm, V55, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.BsptR, "BSPT (R, Rp, Rc)", Pipe, ThreadCatalogueFamily.Pipe, Mm, V55 with { TaperOnDiameter = IsoPipeThreadGeometry.DiameterTaper }, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.Pg, "Pg", Pipe, ThreadCatalogueFamily.Pg, Mm, new(ThreadCatalogueProfile.RoundedV, new(40, 40)), CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.Acme, "Acme", Power, ThreadCatalogueFamily.Acme, Inch, AcmeForm, SupportsOffListSizes: true, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.StubAcme, "Stub Acme", Power, ThreadCatalogueFamily.Acme, Inch, AcmeForm, SupportsOffListSizes: true, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.Trapezoidal, "Trapezoidal (Tr)", Power, ThreadCatalogueFamily.Trapezoidal, Mm, new(ThreadCatalogueProfile.Trapezoidal, new(15, 15)), SupportsOffListSizes: true),
        new(ThreadCatalogueItem.Square, "Square", Power, ThreadCatalogueFamily.Square, Mm, new(ThreadCatalogueProfile.Square, null)),
        new(ThreadCatalogueItem.ButtressMetric, "Buttress, metric (DIN 513)", Power, ThreadCatalogueFamily.Buttress, Mm, new(ThreadCatalogueProfile.Buttress, new(3, 30)), SupportsOffListSizes: true),
        new(ThreadCatalogueItem.ButtressInch, "Buttress, inch (ANSI B1.9)", Power, ThreadCatalogueFamily.Buttress, Inch, new(ThreadCatalogueProfile.Buttress, new(7, 45)), SupportsOffListSizes: true, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.WhitworthBsw, "Whitworth BSW", Speciality, ThreadCatalogueFamily.Whitworth, Inch, V55, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.WhitworthBsf, "Whitworth BSF", Speciality, ThreadCatalogueFamily.Whitworth, Inch, V55, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.Ba, "BA", Speciality, ThreadCatalogueFamily.Whitworth, Mm, new(ThreadCatalogueProfile.RoundedV, new(23.75, 23.75))),
        new(ThreadCatalogueItem.Knuckle, "Knuckle (Rd, DIN 405)", Speciality, ThreadCatalogueFamily.Knuckle, Mm, new(ThreadCatalogueProfile.Round, new(15, 15)), CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.StiInch, "STI, inch", Speciality, ThreadCatalogueFamily.Sti, Inch, V60, SupportsExternal: false, CountsThreadsPerInch: true),
        new(ThreadCatalogueItem.StiMetric, "STI, metric", Speciality, ThreadCatalogueFamily.Sti, Mm, V60),
        new(ThreadCatalogueItem.Custom, "Custom", ThreadCatalogueGroup.Custom, ThreadCatalogueFamily.Custom, Mm, V60),
    ];

    private static readonly ImmutableArray<string> GroupNames =
        ["1. Metric and unified fastener threads", "2. Pipe and sealing threads", "3. Power transmission and motion threads",
         "4. Speciality and legacy threads", "5. Custom threads"];

    /// <summary>Gets all catalogue items in the source order.</summary>
    public static ImmutableArray<ThreadCatalogueItemInfo> GetItems() => Items;

    /// <summary>Gets the metadata of one item.</summary>
    public static ThreadCatalogueItemInfo GetItem(ThreadCatalogueItem item) => (uint)item < Items.Length ? Items[(int)item] :
        throw new ArgumentOutOfRangeException(nameof(item), item, "The thread catalogue item is unrecognized.");

    /// <summary>Gets the items in a group in catalogue order.</summary>
    public static ImmutableArray<ThreadCatalogueItemInfo> GetItems(ThreadCatalogueGroup group) => [.. Items.Where(item => item.Group == group)];

    /// <summary>Gets the items of a standards family in catalogue order.</summary>
    public static ImmutableArray<ThreadCatalogueItemInfo> GetItems(ThreadCatalogueFamily family) => [.. Items.Where(item => item.Family == family)];

    /// <summary>Gets the items of a related size series in catalogue order.</summary>
    public static ImmutableArray<ThreadCatalogueItemInfo> GetItems(ThreadCatalogueSeriesFamily related) => [.. Items.Where(item => item.SeriesFamily == related)];

    /// <summary>Gets the group's numbered name as the catalogue writes it.</summary>
    public static string GetGroupName(ThreadCatalogueGroup group) => (uint)group < GroupNames.Length ? GroupNames[(int)group] :
        throw new ArgumentOutOfRangeException(nameof(group), group, "The thread catalogue group is unrecognized.");

    /// <summary>Gets the standards family's identifier used in the source.</summary>
    public static string GetFamilyName(ThreadCatalogueFamily family) => Enum.IsDefined(family) ? family.ToString().ToLowerInvariant() :
        throw new ArgumentOutOfRangeException(nameof(family), family, "The thread catalogue family is unrecognized.");

    /// <summary>Looks up an item's published name, ignoring case and surrounding whitespace.</summary>
    public static bool TryGetItem(string? name, out ThreadCatalogueItemInfo info)
    {
        var text = name.AsSpan().Trim();
        foreach (var candidate in Items)
        {
            if (!text.Equals(candidate.Name, StringComparison.OrdinalIgnoreCase))
                continue;
            info = candidate;
            return true;
        }
        info = default;
        return false;
    }

    /// <summary>Looks up a group's numbered name, ignoring case and surrounding whitespace.</summary>
    public static bool TryGetGroup(string? name, out ThreadCatalogueGroup group)
    {
        var text = name.AsSpan().Trim();
        for (var i = 0; i < GroupNames.Length; i++)
        {
            if (!text.Equals(GroupNames[i], StringComparison.OrdinalIgnoreCase))
                continue;
            group = (ThreadCatalogueGroup)i;
            return true;
        }
        group = default;
        return false;
    }

    private static ThreadCatalogueItemInfo Unified(ThreadCatalogueItem item, string name, bool offList = false) =>
        new(item, name, Fastener, ThreadCatalogueFamily.Unified, Inch, V60, ThreadCatalogueSeriesFamily.Unified, offList, CountsThreadsPerInch: true);
}
