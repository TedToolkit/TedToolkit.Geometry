// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts read_as_written and its diagnostics from solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

/// <summary>The reason a designation fails strict reading.</summary>
public enum ThreadDesignationRefusalKind
{
    /// <summary>The text did not describe a thread that the catalogue could read.</summary>
    Refused,
    /// <summary>A metric size was followed by a class the standard does not define.</summary>
    NotAClass,
    /// <summary>The text wrote the same metric class twice for one thread.</summary>
    RepeatedClass,
    /// <summary>The Unified symbol names a different series than the size and pitch do.</summary>
    SymbolMismatch,
}

/// <summary>Details of a designation refused by strict reading.</summary>
/// <param name="Kind">The reason for refusal.</param>
/// <param name="WrittenClass">The text of an invalid or repeated class, when present.</param>
/// <param name="NamedItem">The item named by a mismatched series symbol, when present.</param>
/// <param name="FoundThread">The thread given by the size and pitch of a mismatched designation, when present.</param>
public readonly record struct ThreadDesignationRefusal(ThreadDesignationRefusalKind Kind, string? WrittenClass = null,
    ThreadCatalogueItem? NamedItem = null, ThreadCatalogueEntry? FoundThread = null);

public static partial class ThreadCatalogue
{
    /// <summary>Reads a designation after trimming its spaces and checks whether its written class and series agree with the standard.</summary>
    /// <returns>True when the designation is accepted. Otherwise the refusal identifies the reason.</returns>
    public static bool TryReadDesignationAsWritten(string? designation, out ThreadDesignationReading reading, out ThreadDesignationRefusal refusal) =>
        TryReadDesignationAsWritten(designation, out reading, out refusal, out _);

    internal static bool TryReadDesignationAsWritten(string? designation, out ThreadDesignationReading reading, out ThreadDesignationRefusal refusal,
        out CustomThreadRefusal? customRefusal)
    {
        refusal = default;
        customRefusal = null;
        var text = designation?.Trim() ?? string.Empty;
        var callout = WithoutHand(text.Replace('\u2013', '-'), out _);
        var dash = callout.LastIndexOf('-');
        var writtenClass = dash < 0 ? string.Empty : callout[(dash + 1)..].Trim();
        var shapedAsMetricClass = writtenClass.Length is 2 or 4 && IsGradeAndLetter(writtenClass.AsSpan(0, 2)) &&
            (writtenClass.Length == 2 || IsGradeAndLetter(writtenClass.AsSpan(2, 2)));
        if (!TryReadDesignation(text, out var candidate, out var customDiagnostic))
        {
            reading = default;
            refusal = shapedAsMetricClass && TryReadDesignation(callout[..dash].Trim(), out var sized) && IsIsoMetric(sized.Thread.Item)
                ? new(ThreadDesignationRefusalKind.NotAClass, writtenClass)
                : new(ThreadDesignationRefusalKind.Refused);
            if (refusal.Kind == ThreadDesignationRefusalKind.Refused)
                customRefusal = customDiagnostic;
            return false;
        }

        var lastWord = callout.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries).LastOrDefault() ?? string.Empty;
        var classAt = lastWord.IndexOf('-');
        var symbol = (classAt < 0 ? lastWord : lastWord[..classAt]).ToUpperInvariant();
        var namedItem = symbol switch
        {
            "UNC" => ThreadCatalogueItem.Unc,
            "UNF" => ThreadCatalogueItem.Unf,
            "UNEF" => ThreadCatalogueItem.Unef,
            _ => (ThreadCatalogueItem?)null,
        };
        if (namedItem is { } named && named != candidate.Thread.Item)
        {
            reading = default;
            refusal = new(ThreadDesignationRefusalKind.SymbolMismatch, NamedItem: named, FoundThread: candidate.Thread);
            return false;
        }
        if (IsIsoMetric(candidate.Thread.Item) && shapedAsMetricClass && writtenClass.Length == 4 && writtenClass.AsSpan(0, 2).SequenceEqual(writtenClass.AsSpan(2)))
        {
            reading = default;
            refusal = new(ThreadDesignationRefusalKind.RepeatedClass, writtenClass);
            return false;
        }
        reading = candidate;
        return true;
    }

    private static bool IsIsoMetric(ThreadCatalogueItem item) => item is ThreadCatalogueItem.IsoMetricCoarse or ThreadCatalogueItem.IsoMetricFine;
    private static bool IsGradeAndLetter(ReadOnlySpan<char> text) => char.IsAsciiDigit(text[0]) && char.IsAsciiLetter(text[1]);
}
