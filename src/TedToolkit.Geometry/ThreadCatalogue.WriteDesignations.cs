// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the numerical size writer and thread spelling from solidcore/src/threads/catalogue.rs.

using System.Diagnostics.CodeAnalysis;
using System.Text;

namespace TedToolkit.Geometry;

public static partial class ThreadCatalogue
{
    /// <summary>Formats a catalogue size from its basic major diameter and pitch, both in millimetres.</summary>
    /// <remarks>Where the item supports off-list sizes, the dimensions must fit the standard's exact size representation and describe a valid thread.</remarks>
    public static bool TryFormatSize(ThreadCatalogueItem item, double majorDiameterMillimetres, double pitchMillimetres,
        [NotNullWhen(true)] out string? designation)
    {
        designation = null;
        if (TryFindSizeMillimetres(item, majorDiameterMillimetres, pitchMillimetres, out var listed))
        {
            designation = listed.Designation;
            return true;
        }

        var info = GetItem(item);
        if (!info.SupportsOffListSizes || majorDiameterMillimetres is not (> 0 and <= 10_000) || !(pitchMillimetres > 0 && pitchMillimetres <= majorDiameterMillimetres))
            return false;

        string candidate;
        if (info.Unit == ThreadCatalogueUnit.Inch)
        {
            if (!TryGetInchUnits(majorDiameterMillimetres / InchToMillimetres, 10_000, out var major) ||
                !TryGetInchUnits(InchToMillimetres / pitchMillimetres, 100, out var pitchCount))
                return false;
            var nominal = new UnifiedThreadNominalSize(major);
            candidate = item switch
            {
                ThreadCatalogueItem.Uns => $"{nominal.Format()}-{FormatPitchCount(pitchCount)} UNS",
                ThreadCatalogueItem.Acme => FormatInchSize(nominal, pitchCount, "ACME", hyphenated: false),
                ThreadCatalogueItem.StubAcme => FormatInchSize(nominal, pitchCount, "Stub ACME", hyphenated: false),
                _ => FormatInchSize(nominal, pitchCount, "BUTT", hyphenated: true),
            };
            if (!TryReadExtendedInchDesignation(candidate, isLeftHanded: false, out _))
                return false;
        }
        else
        {
            var major = Math.Round(majorDiameterMillimetres * MillionthsPerMillimetre, MidpointRounding.AwayFromZero) / MillionthsPerMillimetre;
            var pitch = Math.Round(pitchMillimetres * MillionthsPerMillimetre, MidpointRounding.AwayFromZero) / MillionthsPerMillimetre;
            if (!(major > 0 && pitch > 0) || Math.Abs(major - majorDiameterMillimetres) > MillimetreLookupTolerance ||
                Math.Abs(pitch - pitchMillimetres) > MillimetreLookupTolerance)
                return false;
            var symbol = item switch
            {
                ThreadCatalogueItem.Mj => "MJ",
                ThreadCatalogueItem.Trapezoidal => "Tr ",
                ThreadCatalogueItem.ButtressMetric => "S",
                _ => "M",
            };
            candidate = FormatMetricSize(symbol, major, pitch);
            if (!TryReadExtendedMetricDesignation(candidate, isLeftHanded: false, out _))
                return false;
        }
        designation = candidate;
        return true;
    }

    /// <summary>Formats a thread's canonical size with a supplied class and handedness.</summary>
    /// <remarks>The input designation is read with the strict spelling rules. The supplied class text is appended verbatim up to 64 UTF-8 bytes.</remarks>
    public static bool TryFormatDesignation(string? designation, string? className, bool isLeftHanded, [NotNullWhen(true)] out string? formatted)
    {
        formatted = null;
        if ((className is { } name && (name.Length > MaximumDesignationBytes || Encoding.UTF8.GetByteCount(name) > MaximumDesignationBytes)) ||
            !TryReadDesignationAsWritten(designation, out var reading, out _))
            return false;
        var suffix = className is null ? string.Empty : "-" + className;
        formatted = reading.Thread.Designation + suffix + (isLeftHanded ? "-LH" : string.Empty);
        return true;
    }

    private static bool TryGetInchUnits(double value, double multiplier, out uint count)
    {
        count = 0;
        var rounded = Math.Round(value * multiplier, MidpointRounding.AwayFromZero);
        if (!(rounded is >= 1 and <= uint.MaxValue) || Math.Abs(value - rounded / multiplier) > StandardLookupTolerance)
            return false;
        count = (uint)rounded;
        return true;
    }
}
