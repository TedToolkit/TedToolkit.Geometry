// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts catalogue conversion from solidcore-convert/src/threads.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts thread catalogue data to portable records.</summary>
public static partial class ThreadCatalogueConverter
{
    /// <summary>Reads the series identifier of a portable thread item.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The item is unrecognized.</exception>
    public static ThreadCatalogueItem ToKernel(ThreadItemRecord item) => Enum.IsDefined(item)
        ? (ThreadCatalogueItem)item : throw new ArgumentOutOfRangeException(nameof(item), item, "The thread item is unrecognized.");

    /// <summary>Reads a portable tolerance class name and side.</summary>
    public static ThreadCatalogueClass ToKernel(ThreadClassRecord toleranceClass) =>
        new(toleranceClass.Name, ThreadGrooveConverter.ToKernel(toleranceClass.Side));

    /// <summary>Writes the metadata of a thread catalogue item.</summary>
    public static ThreadCatalogueItemRecord ToRecord(ThreadCatalogueItemInfo item) =>
        new((ThreadItemRecord)item.Item, item.Name, (ThreadCatalogueGroupRecord)item.Group, ThreadCatalogue.GetGroupName(item.Group),
            (ThreadSeriesFamilyRecord?)item.SeriesFamily, item.SupportsExternal, item.SupportsInternal, (ThreadUnitRecord)item.Unit,
            (ThreadProfileRecord)item.Form.Profile, item.SupportsOffListSizes, item.UsesIso4753Tip);

    /// <summary>Writes the complete data of a resolved thread designation.</summary>
    public static CatalogueThreadRecord ToRecord(ThreadCatalogueDescription description)
    {
        ArgumentNullException.ThrowIfNull(description);
        var reading = description.Reading;
        return new(reading.Thread.Designation, reading.IsListed, reading.Starts, reading.IsLeftHanded, reading.ClassName,
            (ThreadItemRecord)description.Item.Item, (ThreadCatalogueGroupRecord)description.Item.Group, (ThreadUnitRecord)description.Dimensions.Unit,
            ToRecord(description.Dimensions), ToRecord(description.Dimensions.ToMillimetres()), ToRecord(description.Form),
            [.. description.Classes.Select(ToRecord)], ToRecord(description.Standing), description.Nominal,
            description.CustomProfile is { } custom ? new CustomThreadProfileRecord((CustomThreadFormRecord)custom.Form, custom.IncludedAngleDegrees) : null);
    }

    /// <summary>Writes the diagnostic from strict reading of a designation.</summary>
    public static ThreadCatalogueRefusalRecord ToRecord(ThreadDesignationRefusal refusal) =>
        new((ThreadCatalogueRefusalKindRecord)refusal.Kind, refusal.WrittenClass, (ThreadItemRecord?)refusal.NamedItem, refusal.FoundThread?.Designation);

    internal static ThreadCatalogueRefusalRecord ToRecord(ThreadDesignationRefusal refusal, CustomThreadRefusal? customRefusal)
    {
        var record = ToRecord(refusal);
        return customRefusal is { } custom ? record with { CustomRefusal = ThreadGrooveConverter.ToRecord(custom) } : record;
    }

    /// <summary>Writes the size limits and evidence supplied for a thread class.</summary>
    public static ThreadClassLimitsRecord ToRecord(ThreadCatalogueClassLimits limits) => new(ToRecord(limits.Class), (ThreadUnitRecord)limits.Unit,
        ToRecord(limits.Limits), ToRecord(limits.LimitsMillimetres), (ThreadLimitProvenanceRecord?)limits.Provenance);

    private static ThreadDimensionsRecord ToRecord(ThreadCatalogueBasicDimensions dimensions) =>
        new((ThreadUnitRecord)dimensions.Unit, dimensions.MajorDiameter, dimensions.Pitch, dimensions.ThreadsPerInch, dimensions.PitchDiameter,
            dimensions.InternalMinorDiameter, dimensions.ExternalMinorDiameter, dimensions.InternalMajorDiameter, dimensions.ThreadHeight, dimensions.CrestClearance,
            dimensions.ExternalRootRadii is { } radii ? new ThreadRootRadiiRecord(radii.Minimum, radii.Maximum) : null, dimensions.CrestAndRootRadius,
            dimensions.PitchDiameterAtSmallEnd, dimensions.EffectiveThreadLength);

    private static ThreadFormRecord ToRecord(ThreadCatalogueForm form) => new((ThreadProfileRecord)form.Profile,
        form.Flanks is { } angles ? new ThreadFlanksRecord(angles.FirstDegrees, angles.SecondDegrees) : null, form.IncludedAngleDegrees, form.TaperOnDiameter);

    private static ThreadClassRecord ToRecord(ThreadCatalogueClass toleranceClass) => new(toleranceClass.Name, (ThreadSideRecord)toleranceClass.Side);

    private static ThreadStandingRecord ToRecord(ThreadStanding standing) =>
        new((ThreadStandingKindRecord)standing.Kind, (ThreadBasisRecord?)standing.Sizes, (ThreadBasisRecord?)standing.Dimensions, standing.Sources);

    private static ThreadSizeLimitsRecord ToRecord(ThreadSizeLimits limits) =>
        new(new(limits.Major.Minimum, limits.Major.Maximum), new(limits.Pitch.Minimum, limits.Pitch.Maximum), new(limits.Minor.Minimum, limits.Minor.Maximum));
}
