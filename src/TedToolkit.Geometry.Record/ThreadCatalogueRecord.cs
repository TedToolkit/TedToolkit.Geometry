// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable catalogue contracts in solidcore-record/src/threads.rs.

using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>The standard series containing a catalogue thread.</summary>
public enum ThreadItemRecord
{
    /// <summary>ISO metric coarse.</summary>
    IsoMetricCoarse,
    /// <summary>ISO metric fine.</summary>
    IsoMetricFine,
    /// <summary>MJ threads.</summary>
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
    /// <summary>UNJ threads.</summary>
    Unj,
    /// <summary>American taper pipe.</summary>
    Npt,
    /// <summary>American dryseal taper pipe.</summary>
    Nptf,
    /// <summary>American straight mechanical pipe.</summary>
    Npsm,
    /// <summary>American straight loose-fitting pipe.</summary>
    Npsl,
    /// <summary>American hose coupling threads.</summary>
    Npsh,
    /// <summary>ISO 228-1 G pipe threads.</summary>
    BsppG,
    /// <summary>ISO 7-1 R, Rc and Rp pipe threads.</summary>
    BsptR,
    /// <summary>Pg conduit threads.</summary>
    Pg,
    /// <summary>General-purpose Acme.</summary>
    Acme,
    /// <summary>Stub Acme.</summary>
    StubAcme,
    /// <summary>ISO trapezoidal threads.</summary>
    Trapezoidal,
    /// <summary>Square threads.</summary>
    Square,
    /// <summary>Metric buttress threads.</summary>
    ButtressMetric,
    /// <summary>Inch buttress threads.</summary>
    ButtressInch,
    /// <summary>British Standard Whitworth.</summary>
    WhitworthBsw,
    /// <summary>British Standard Fine.</summary>
    WhitworthBsf,
    /// <summary>British Association threads.</summary>
    Ba,
    /// <summary>Knuckle threads.</summary>
    Knuckle,
    /// <summary>Inch insert threads.</summary>
    StiInch,
    /// <summary>Metric insert threads.</summary>
    StiMetric,
    /// <summary>A user-defined thread.</summary>
    Custom,
}

/// <summary>The application group of a thread catalogue item.</summary>
public enum ThreadCatalogueGroupRecord
{
    /// <summary>Metric and Unified fasteners.</summary>
    Fastener,
    /// <summary>Pipe and sealing threads.</summary>
    Pipe,
    /// <summary>Power transmission and motion threads.</summary>
    Power,
    /// <summary>Speciality and legacy forms.</summary>
    Speciality,
    /// <summary>User-defined threads.</summary>
    Custom,
}

/// <summary>The size-sharing families of specified thread series.</summary>
public enum ThreadSeriesFamilyRecord
{
    /// <summary>ISO metric coarse and fine.</summary>
    IsoMetric,
    /// <summary>Unified series.</summary>
    Unified,
}

/// <summary>The standard unit of a thread's basic dimensions.</summary>
public enum ThreadUnitRecord
{
    /// <summary>Lengths in inches.</summary>
    Inch,
    /// <summary>Lengths in millimetres.</summary>
    Millimetre,
}

/// <summary>The shape of a thread profile.</summary>
public enum ThreadProfileRecord
{
    /// <summary>A V profile.</summary>
    V,
    /// <summary>A V profile with rounded crests and roots.</summary>
    RoundedV,
    /// <summary>A trapezoidal profile.</summary>
    Trapezoidal,
    /// <summary>An asymmetric buttress profile.</summary>
    Buttress,
    /// <summary>A round profile.</summary>
    Round,
    /// <summary>A square profile.</summary>
    Square,
}

/// <summary>The name, placement and basic shape of a thread catalogue item.</summary>
/// <param name="Item">The series identifier.</param>
/// <param name="Name">The catalogue's name of the series.</param>
/// <param name="Group">The application group.</param>
/// <param name="GroupName">The catalogue's name of the group.</param>
/// <param name="Family">The size-sharing standards family, where present.</param>
/// <param name="SupportsExternal">Whether the item supplies external sizes.</param>
/// <param name="SupportsInternal">Whether the item supplies internal sizes.</param>
/// <param name="Unit">The standard unit of the series.</param>
/// <param name="Profile">The series' basic profile.</param>
/// <param name="SupportsOffListSizes">Whether the series has a rule for off-list sizes.</param>
/// <param name="UsesIso4753Tip">Whether the item uses the ISO 4753 chamfer convention.</param>
public readonly record struct ThreadCatalogueItemRecord(ThreadItemRecord Item, string Name, ThreadCatalogueGroupRecord Group, string GroupName,
    ThreadSeriesFamilyRecord? Family, bool SupportsExternal, bool SupportsInternal, ThreadUnitRecord Unit, ThreadProfileRecord Profile,
    bool SupportsOffListSizes, bool UsesIso4753Tip);

/// <summary>A pair of flank inclinations in degrees from the radial direction.</summary>
public readonly record struct ThreadFlanksRecord(double FirstDegrees, double SecondDegrees);

/// <summary>The actual shape and taper of a resolved thread.</summary>
public readonly record struct ThreadFormRecord(ThreadProfileRecord Profile, ThreadFlanksRecord? Flanks, double? IncludedAngleDegrees, double? TaperOnDiameter);

/// <summary>The lower and upper bound on the external root radius.</summary>
public readonly record struct ThreadRootRadiiRecord(double Minimum, double Maximum);

/// <summary>The basic dimensions provided by a thread standard in one unit.</summary>
public readonly record struct ThreadDimensionsRecord(ThreadUnitRecord Unit, double MajorDiameter, double Pitch, double? ThreadsPerInch,
    double? PitchDiameter, double? InternalMinorDiameter, double? ExternalMinorDiameter, double? InternalMajorDiameter, double? ThreadHeight,
    double? CrestClearance, ThreadRootRadiiRecord? ExternalRootRadii, double? CrestAndRootRadius, double? PitchDiameterAtSmallEnd, double? EffectiveThreadLength);

/// <summary>A canonical class name and its thread side.</summary>
public readonly record struct ThreadClassRecord(string Name, ThreadSideRecord Side);

/// <summary>The catalogue's source category for a resolved thread.</summary>
public enum ThreadStandingKindRecord
{
    /// <summary>The standard or handbook defines tolerance classes.</summary>
    Standard,
    /// <summary>A publisher supplies the reference dimensions.</summary>
    Publishers,
    /// <summary>The caller supplies the profile size.</summary>
    UserDefined,
}

/// <summary>The basis of a family-specific thread size or shape rule.</summary>
public enum ThreadBasisRecord
{
    /// <summary>The rule is inferred from published numbers.</summary>
    InferredFromPublishedNumbers,
    /// <summary>The reference gives a list of sizes.</summary>
    SuppliedSizeList,
}

/// <summary>The thread's source category and optional family evidence.</summary>
public readonly record struct ThreadStandingRecord(ThreadStandingKindRecord Kind, ThreadBasisRecord? Sizes,
    ThreadBasisRecord? Dimensions, string? Sources);

/// <summary>A custom profile construction.</summary>
public enum CustomThreadFormRecord
{
    /// <summary>A symmetric V.</summary>
    V,
    /// <summary>A 30-degree trapezoid.</summary>
    Trapezoidal,
    /// <summary>A 29-degree Acme profile.</summary>
    Acme,
    /// <summary>A metric buttress profile.</summary>
    MetricButtress,
    /// <summary>An inch buttress profile.</summary>
    InchButtress,
    /// <summary>A square profile.</summary>
    Square,
}

/// <summary>The construction used for a custom thread and the included angle of a V.</summary>
public readonly record struct CustomThreadProfileRecord(CustomThreadFormRecord Form, double? IncludedAngleDegrees);

/// <summary>The portable description of a resolved thread with both standard-unit and millimetre dimensions.</summary>
public sealed record CatalogueThreadRecord(string Designation, bool IsListed, int Starts, bool IsLeftHanded, string? ClassName,
    ThreadItemRecord Item, ThreadCatalogueGroupRecord Group, ThreadUnitRecord Unit, ThreadDimensionsRecord Dimensions,
    ThreadDimensionsRecord DimensionsMillimetres, ThreadFormRecord Form, ImmutableArray<ThreadClassRecord> Classes,
    ThreadStandingRecord Standing, string Nominal, CustomThreadProfileRecord? CustomProfile);

/// <summary>The lower and upper limits of a thread diameter, where supplied.</summary>
public readonly record struct ThreadDiameterBoundsRecord(double? Minimum, double? Maximum);

/// <summary>The size limits of all three standard thread diameters.</summary>
public readonly record struct ThreadSizeLimitsRecord(ThreadDiameterBoundsRecord Major, ThreadDiameterBoundsRecord Pitch, ThreadDiameterBoundsRecord Minor);

/// <summary>The reference support for a portable class limit.</summary>
public enum ThreadLimitProvenanceRecord
{
    /// <summary>The handbook tabulates the size and class.</summary>
    HandbookTable,
    /// <summary>The limits use the handbook's construction.</summary>
    HandbookConstruction,
    /// <summary>The specification tabulates the size and class.</summary>
    SpecificationTable,
    /// <summary>The limits use the specification's construction.</summary>
    SpecificationConstruction,
    /// <summary>The tolerance is printed in the inch buttress table.</summary>
    Table,
    /// <summary>The tolerance follows the inch buttress formula.</summary>
    Formula,
    /// <summary>The standard describes the deviation and tolerances.</summary>
    Standard,
    /// <summary>Two publishers give the pitch diameter tolerance.</summary>
    TwoPublishers,
    /// <summary>A reference page gives the pitch diameter tolerance.</summary>
    ReferencePage,
}

/// <summary>The portable size limits and source of a thread class.</summary>
public readonly record struct ThreadClassLimitsRecord(ThreadClassRecord Class, ThreadUnitRecord Unit, ThreadSizeLimitsRecord Limits,
    ThreadSizeLimitsRecord LimitsMillimetres, ThreadLimitProvenanceRecord? Provenance);

/// <summary>The reason a portable catalogue designation was refused.</summary>
public enum ThreadCatalogueRefusalKindRecord
{
    /// <summary>The catalogue did not resolve the input to a thread.</summary>
    Refused,
    /// <summary>The written metric class is unavailable.</summary>
    NotAClass,
    /// <summary>The class was written twice.</summary>
    RepeatedClass,
    /// <summary>The size and pitch belong to a different series than the indicated symbol.</summary>
    SymbolMismatch,
    /// <summary>The thread has no class with the requested name and side.</summary>
    ClassNotOffered,
    /// <summary>The requested operation is invalid for the resolved thread.</summary>
    Invalid,
}

/// <summary>The diagnostic details of an invalid catalogue callout.</summary>
public readonly record struct ThreadCatalogueRefusalRecord(ThreadCatalogueRefusalKindRecord Kind, string? WrittenClass,
    ThreadItemRecord? NamedItem, string? FoundDesignation, ThreadClassRecord? RequestedClass = null, string? Detail = null)
{
    /// <summary>Gets the structured diagnostic when a written custom designation could not be read.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public ThreadGrooveRefusalRecord? CustomRefusal { get; init; }
}
