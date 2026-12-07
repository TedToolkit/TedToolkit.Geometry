// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable tap-drill queries from solidcore-ops/src/threads.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class ThreadCatalogueOperations
{
    /// <summary>Gets the listed or rule-supplied tap drills of a portable thread designation.</summary>
    public static bool TryGetTapDrills(string? designation, out ImmutableArray<ThreadCatalogueTapDrillRecord> drills, out ThreadCatalogueRefusalRecord refusal)
    {
        drills = [];
        refusal = default;
        if (!ThreadCatalogue.TryReadDesignationAsWritten(designation, out var reading, out var diagnostic))
        {
            refusal = ThreadCatalogueConverter.ToRecord(diagnostic);
            return false;
        }
        if (!ThreadCatalogue.TryGetTapDrills(reading.Thread.Designation, out var resolved))
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.Refused, null, null, null);
            return false;
        }
        drills = [.. resolved.Select(ThreadCatalogueConverter.ToRecord)];
        return true;
    }

    /// <summary>Gets the default tap drill and the table and unit of its published source.</summary>
    public static bool TryGetDefaultDrill(string? designation, out ThreadCatalogueDefaultDrillRecord drill, out ThreadCatalogueRefusalRecord refusal)
    {
        drill = default;
        refusal = default;
        if (!ThreadCatalogue.TryReadDesignationAsWritten(designation, out var reading, out var diagnostic))
        {
            refusal = ThreadCatalogueConverter.ToRecord(diagnostic);
            return false;
        }
        if (!ThreadCatalogue.TryGetDefaultDrill(reading.Thread.Designation, out var resolved))
        {
            refusal = new(ThreadCatalogueRefusalKindRecord.Refused, null, null, null);
            return false;
        }
        drill = ThreadCatalogueConverter.ToRecord(resolved);
        return true;
    }
}
