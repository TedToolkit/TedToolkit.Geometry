// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts designation normalization and family readers from solidcore/src/threads/catalogue.rs.

using System.Collections.Frozen;
using System.Text;

namespace TedToolkit.Geometry;

/// <summary>A catalogue thread identified by a written callout.</summary>
/// <param name="Thread">The thread geometry identified by the callout.</param>
/// <param name="IsListed">Whether the thread appears in its item's main listing.</param>
/// <param name="IsLeftHanded">Whether the callout specifies a left-hand thread.</param>
/// <param name="Starts">The number of starts specified by the lead and pitch, or one for a callout without a lead.</param>
/// <param name="ClassName">The canonical class name when the callout includes one.</param>
public readonly record struct ThreadDesignationReading(ThreadCatalogueEntry Thread, bool IsListed, bool IsLeftHanded, int Starts = 1, string? ClassName = null)
{
    // The fallback and family readers can produce the same text with different class availability.
    internal bool IsSpecialButtress { get; init; }
}

public static partial class ThreadCatalogue
{
    private const int MaximumDesignationBytes = 64;

    private static readonly Lazy<FrozenDictionary<string, ThreadCatalogueEntry>> ListedDesignations = new(() =>
        Items.SelectMany(info => GetEntries(info.Item)).ToFrozenDictionary(entry => entry.Designation, StringComparer.Ordinal));

    /// <summary>Reads a thread designation and any tolerance class, lead or left-hand marker it supplies.</summary>
    /// <remarks>The normalized UTF-8 callout can contain at most 64 bytes. An internal <c>Rc</c> or <c>Rp</c> mate has <c>IsListed</c> false.</remarks>
    public static bool TryReadDesignation(string? designation, out ThreadDesignationReading reading) =>
        TryReadDesignation(designation, out reading, out _);

    private static bool TryReadDesignation(string? designation, out ThreadDesignationReading reading, out CustomThreadRefusal? customRefusal)
    {
        reading = default;
        customRefusal = null;
        if (designation is null || designation.Length > MaximumDesignationBytes)
            return false;
        var text = designation.Replace('\u2013', '-');
        if (Encoding.UTF8.GetByteCount(text) > MaximumDesignationBytes)
            return false;
        text = WithoutHand(text, out var leftHanded);

        var listed = ListedDesignations.Value;
        if (listed.TryGetValue(text, out var entry) ||
            (GetFamilyDesignation(text) is { } canonical && listed.TryGetValue(canonical, out entry)))
        {
            reading = new(entry, IsListed: true, leftHanded);
            return true;
        }
        if (TryParseIsoDesignation(text, out var pipe, out var pipeClass))
        {
            var item = pipe.Series == IsoPipeThreadSeries.G ? ThreadCatalogueItem.BsppG : ThreadCatalogueItem.BsptR;
            reading = new(Iso(item, pipe), IsListed: pipe.Series is IsoPipeThreadSeries.G or IsoPipeThreadSeries.R, leftHanded, ClassName: pipeClass);
            return true;
        }
        if (TryReadExtendedMetricDesignation(text, leftHanded, out reading) || TryReadExtendedInchDesignation(text, leftHanded, out reading))
            return true;
        if (CustomThread.TryParse(text, out var custom, out var diagnostic, out var hasCustomPrefix))
        {
            reading = new(new(ThreadCatalogueItem.Custom, custom.Designation, custom.Dimensions.MajorDiameter, custom.Dimensions.Pitch),
                IsListed: false, leftHanded);
            return true;
        }
        if (hasCustomPrefix)
            customRefusal = diagnostic;
        return false;
    }

    private static string WithoutHand(string text, out bool leftHanded)
    {
        var trimmed = text.TrimEnd();
        leftHanded = trimmed.EndsWith("LH", StringComparison.OrdinalIgnoreCase);
        return leftHanded ? trimmed[..^2].TrimEnd().TrimEnd('-').TrimEnd() : text;
    }

    private static string? GetFamilyDesignation(string text)
    {
        if (MetricThreadCatalogue.TryParseDesignation(text, out var metric))
            return metric.ToString();
        if (UnifiedThreadCatalogue.TryParseDesignation(text, out var unified))
            return unified.ToString();
        if (UnjThreadCatalogue.TryParseDesignation(text, out var unj))
            return unj.ToString();
        if (AmericanPipeThreadCatalogue.TryParseDesignation(text.ToUpperInvariant(), out var pipe))
            return pipe.ToString();
        if (HoseThreadCatalogue.TryParseDesignation(text, out var hose))
            return hose.ToString();
        if (PgThreadCatalogue.TryParseDesignation(text, out var pg))
            return pg.ToString();
        if (AcmeThreadCatalogue.TryParseDesignation(text, out var acme))
            return acme.ToString();
        if (TrapezoidalThreadCatalogue.TryParseDesignation(text, out var trapezoidal))
            return trapezoidal.ToString();
        if (SquareThreadCatalogue.TryParseDesignation(text, out var square))
            return square.ToString();
        if (ButtressThreadCatalogue.TryParseDesignation(text, out var buttress))
            return buttress.ToString();
        if (WhitworthThreadCatalogue.TryParseDesignation(text, out var whitworth))
            return whitworth.ToString();
        if (KnuckleThreadCatalogue.TryParseDesignation(text, out var knuckle))
            return knuckle.ToString();
        return text.TrimEnd().EndsWith("STI", StringComparison.OrdinalIgnoreCase) && StiThreadCatalogue.TryParseDesignation(text, out var sti)
            ? sti.ToString()
            : null;
    }

    private static bool TryParseIsoDesignation(string text, out IsoPipeThreadSize size, out string? className)
    {
        className = null;
        var upper = text.Trim().ToUpperInvariant();
        var (symbol, length) = upper switch
        {
            _ when upper.StartsWith("BSPP", StringComparison.Ordinal) => ("G", 4),
            _ when upper.StartsWith("BSPT", StringComparison.Ordinal) => ("R", 4),
            _ when upper.StartsWith("RP", StringComparison.Ordinal) => ("Rp", 2),
            _ when upper.StartsWith("RC", StringComparison.Ordinal) => ("Rc", 2),
            _ when upper.StartsWith('R') => ("R", 1),
            _ when upper.StartsWith('G') => ("G", 1),
            _ => (null, 0),
        };
        size = default;
        if (symbol is null)
            return false;
        var nominal = upper[length..].Trim();
        if (symbol == "G" && nominal.Length > 0 && nominal[^1] is 'A' or 'B')
        {
            className = nominal[^1..];
            nominal = nominal[..^1].Trim();
        }
        return IsoPipeThreadCatalogue.TryParseDesignation(symbol + " " + nominal, out size);
    }
}
