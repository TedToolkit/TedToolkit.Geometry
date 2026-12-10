// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable thread spelling from solidcore-ops/src/threads.rs.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class ThreadCatalogueOperations
{
    /// <summary>Formats the canonical size of a strictly read designation with the requested class text and handedness.</summary>
    /// <param name="designation">The written thread designation to resolve.</param>
    /// <param name="className">The class text to append verbatim after a hyphen, or <see langword="null"/> to omit the class.</param>
    /// <param name="isLeftHanded">Whether to append the left-hand marker.</param>
    /// <param name="formatted">The full designation on success, or <see langword="null"/> on refusal.</param>
    /// <param name="refusal">The strict designation diagnostic or the reason the class text was refused.</param>
    /// <returns><see langword="true"/> if the designation was read and the supplied class text used at most 64 UTF-8 bytes.</returns>
    public static bool TryFormatDesignation(string? designation, string? className, bool isLeftHanded,
        [NotNullWhen(true)] out string? formatted, out ThreadCatalogueRefusalRecord refusal)
    {
        refusal = default;
        if (ThreadCatalogue.TryFormatDesignation(designation, className, isLeftHanded, out formatted))
            return true;

        // The portable operation reports a malformed designation before an overlong supplied class.
        if (TryReadStrictDesignation(designation, out _, out refusal))
            refusal = new(ThreadCatalogueRefusalKindRecord.Refused, null, null, null, Detail: "class of that name");
        return false;
    }
}
