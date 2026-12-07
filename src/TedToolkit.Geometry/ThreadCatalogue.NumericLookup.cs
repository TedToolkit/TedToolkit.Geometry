// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts catalogue lookup in a standard unit and in millimetres from solidcore/src/threads/catalogue.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class ThreadCatalogue
{
    private const double StandardLookupTolerance = 1e-6;
    private const double MillimetreLookupTolerance = 1e-9;

    /// <summary>Finds the first listed entry matching a major diameter and a pitch in the item's standard length unit.</summary>
    /// <remarks>Both inputs match within 0.000001 of the item's unit. The diameter is the basic geometry used by the catalogue.</remarks>
    public static bool TryFindByStandardDimensions(ThreadCatalogueItem item, double majorDiameter, double pitch, out ThreadCatalogueEntry entry) =>
        TryFindStandard(item, majorDiameter, pitch, useThreadsPerInch: false, out entry);

    /// <summary>Finds the first listed entry matching a major diameter in the item's standard unit and a threads-per-inch count.</summary>
    public static bool TryFindByThreadsPerInch(ThreadCatalogueItem item, double majorDiameter, double threadsPerInch, out ThreadCatalogueEntry entry) =>
        TryFindStandard(item, majorDiameter, threadsPerInch, useThreadsPerInch: true, out entry);

    /// <summary>Finds the first listed size whose major diameter and pitch differ by less than 0.000000001 millimetre.</summary>
    public static bool TryFindSizeMillimetres(ThreadCatalogueItem item, double majorDiameter, double pitch, out ThreadCatalogueEntry entry)
    {
        foreach (var candidate in GetEntries(item))
        {
            if (Math.Abs(candidate.MajorDiameterMillimetres - majorDiameter) < MillimetreLookupTolerance &&
                Math.Abs(candidate.PitchMillimetres - pitch) < MillimetreLookupTolerance)
            {
                entry = candidate;
                return true;
            }
        }
        entry = default;
        return false;
    }

    /// <summary>Gets the listed sizes whose major diameter differs by less than 0.000000001 millimetre, in descending pitch order.</summary>
    public static ImmutableArray<ThreadCatalogueEntry> GetSizesAtMajorDiameterMillimetres(ThreadCatalogueItem item, double majorDiameter) =>
        [.. GetEntries(item).Where(candidate => Math.Abs(candidate.MajorDiameterMillimetres - majorDiameter) < MillimetreLookupTolerance)];

    /// <summary>Gets the largest basic major diameter of the item in millimetres, if it lists any sizes.</summary>
    public static double? GetLargestMajorDiameterMillimetres(ThreadCatalogueItem item)
    {
        var entries = GetEntries(item);
        return entries.IsEmpty ? null : entries[^1].MajorDiameterMillimetres;
    }

    private static bool TryFindStandard(ThreadCatalogueItem item, double majorDiameter, double pitchOrCount, bool useThreadsPerInch, out ThreadCatalogueEntry entry)
    {
        var info = GetItem(item);
        entry = default;
        if (majorDiameter is not (> 0 and <= 100000) || pitchOrCount is not (> 0 and <= 100000) || (useThreadsPerInch && !info.CountsThreadsPerInch))
            return false;
        var scale = info.Unit == ThreadCatalogueUnit.Inch ? InchToMillimetres : 1;
        foreach (var candidate in GetEntries(item))
        {
            var pitch = useThreadsPerInch ? InchToMillimetres / candidate.PitchMillimetres : candidate.PitchMillimetres / scale;
            if (Math.Abs(candidate.MajorDiameterMillimetres / scale - majorDiameter) <= StandardLookupTolerance &&
                Math.Abs(pitch - pitchOrCount) <= StandardLookupTolerance)
            {
                entry = candidate;
                return true;
            }
        }
        return false;
    }
}
