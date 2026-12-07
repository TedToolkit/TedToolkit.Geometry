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
        if (!ThreadCatalogue.TryDescribe(designation, out var description, out var diagnostic))
        {
            refusal = ThreadCatalogueConverter.ToRecord(diagnostic);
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
        refusal = default;
        if (!ThreadCatalogue.TryReadDesignationAsWritten(designation, out var reading, out var diagnostic))
        {
            refusal = ThreadCatalogueConverter.ToRecord(diagnostic);
            return false;
        }
        if (toleranceClass.Side is not (ThreadSideRecord.External or ThreadSideRecord.Internal))
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.ClassNotOffered, null, null, null, toleranceClass);
            return false;
        }

        var canonical = reading.Thread.Designation;
        var requested = ThreadCatalogueConverter.ToKernel(toleranceClass);
        if (ThreadCatalogue.TryGetClassLimits(canonical, requested, out var resolved))
        {
            limits = ThreadCatalogueConverter.ToRecord(resolved);
            return true;
        }
        refusal = ThreadCatalogue.TryGetTaperGauge(canonical, requested, out _)
            ? new(ThreadCatalogueRefusalKindRecord.Invalid, null, null, null, Detail: "The taper thread uses gauge tolerances.")
            : new(ThreadCatalogueRefusalKindRecord.ClassNotOffered, null, null, null, toleranceClass);
        return false;
    }
}
