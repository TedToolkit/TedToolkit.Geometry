// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable thread catalogue discovery from solidcore-ops/src/threads.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Provides portable discovery and designation operations for the thread catalogue.</summary>
public static partial class ThreadCatalogueOperations
{
    /// <summary>Gets the catalogue items and their metadata in catalogue order.</summary>
    public static ImmutableArray<ThreadCatalogueItemRecord> GetItems() => [.. ThreadCatalogue.GetItems().Select(ThreadCatalogueConverter.ToRecord)];

    /// <summary>Gets the metadata of one catalogue item.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The item is unrecognized.</exception>
    public static ThreadCatalogueItemRecord GetItem(ThreadItemRecord item) =>
        ThreadCatalogueConverter.ToRecord(ThreadCatalogue.GetItem(ThreadCatalogueConverter.ToKernel(item)));

    /// <summary>Reads a thread designation according to its standard and returns its portable data.</summary>
    /// <returns>True for a resolved thread. Otherwise the refusal describes the failed reading.</returns>
    public static bool TryFind(string? designation, [NotNullWhen(true)] out CatalogueThreadRecord? thread, out ThreadCatalogueRefusalRecord refusal)
    {
        thread = null;
        refusal = default;
        if (!ThreadCatalogue.TryDescribe(designation, out var description, out var diagnostic, out var customRefusal))
        {
            refusal = ThreadCatalogueConverter.ToRecord(diagnostic, customRefusal);
            return false;
        }
        thread = ThreadCatalogueConverter.ToRecord(description);
        return true;
    }

    /// <summary>Formats a size for a portable item using millimetre dimensions.</summary>
    public static bool TryFormatSize(ThreadItemRecord item, double majorDiameterMillimetres, double pitchMillimetres,
        [NotNullWhen(true)] out string? designation) =>
        ThreadCatalogue.TryFormatSize(ThreadCatalogueConverter.ToKernel(item), majorDiameterMillimetres, pitchMillimetres, out designation);

    /// <summary>Gets the size limits and provenance of a portable class identified by its name and thread side.</summary>
    public static bool TryGetClassLimits(string? designation, ThreadClassRecord toleranceClass, out ThreadClassLimitsRecord limits,
        out ThreadCatalogueRefusalRecord refusal)
    {
        limits = default;
        if (!TryReadStrictDesignation(designation, out var reading, out refusal))
            return false;
        if (toleranceClass.Side is not (ThreadSideRecord.External or ThreadSideRecord.Internal))
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.ClassNotOffered, null, null, null, toleranceClass);
            return false;
        }

        var lookup = reading.IsSpecialButtress ? designation?.Trim() : reading.Thread.Designation;
        var requested = ThreadCatalogueConverter.ToKernel(toleranceClass);
        if (ThreadCatalogue.TryGetClassLimits(lookup, requested, out var resolved))
        {
            limits = ThreadCatalogueConverter.ToRecord(resolved);
            return true;
        }
        if (ThreadCatalogue.TryGetTaperGauge(lookup, requested, out _))
            refusal = new(ThreadCatalogueRefusalKindRecord.Invalid, null, null, null, Detail: "The taper thread uses gauge tolerances.");
        else if (IsOfferedInchButtressFamilyClass(reading, lookup, requested))
            refusal = new(ThreadCatalogueRefusalKindRecord.Invalid, null, null, null,
                Detail: "The buttress class produces invalid or unordered diameter limits.");
        else
            refusal = new(ThreadCatalogueRefusalKindRecord.ClassNotOffered, null, null, null, toleranceClass);
        return false;
    }

    private static bool TryReadStrictDesignation(string? designation, out ThreadDesignationReading reading, out ThreadCatalogueRefusalRecord refusal)
    {
        refusal = default;
        if (ThreadCatalogue.TryReadDesignationAsWritten(designation, out reading, out var diagnostic, out var customRefusal))
            return true;
        refusal = ThreadCatalogueConverter.ToRecord(diagnostic, customRefusal);
        return false;
    }

    private static bool IsOfferedInchButtressFamilyClass(ThreadDesignationReading reading, string? lookup,
        ThreadCatalogueClass requested) =>
        reading.Thread.Item == ThreadCatalogueItem.ButtressInch && !reading.IsSpecialButtress &&
        ThreadCatalogue.TryGetClasses(lookup, out var offered) && offered.Contains(requested);
}
