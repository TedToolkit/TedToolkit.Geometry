// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/profile.rs and the historical hatch pattern facade.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Expands portable patterns into planar hatch geometry.</summary>
public static class HatchOperations
{
    /// <summary>Generates the complete clipped mark sequence from a stored pattern and region.</summary>
    /// <inheritdoc cref="PlanarHatching.Generate" path="/exception"/>
    public static ImmutableArray<HatchMark> Generate(HatchPatternRecord pattern, HatchRegionRecord region)
    {
        var families = HatchConverter.ToKernel(pattern);
        return PlanarHatching.Generate(HatchConverter.ToKernel(region), families.AsSpan());
    }

    /// <summary>Returns the filled disk for a representable dot diameter.</summary>
    public static CircularHatchRegionRecord? CreateDotRegion(Coordinate2 center, double diameter) =>
        PlanarHatching.CreateDotRegion(new(center.X, center.Y), diameter) is { } disk ? HatchConverter.ToRecord(disk) : null;

    /// <summary>Clips an ordered family span to a portable profile and returns the complete portable mark sequence.</summary>
    /// <inheritdoc cref="PlanarHatching.ClipLineFamilies" path="/remarks|/exception"/>
    public static ImmutableArray<HatchMarkRecord> ClipLineFamilies(PlanarProfileRegionRecord region,
        ReadOnlySpan<HatchFamilyRecord> families)
    {
        var kernelFamilies = HatchConverter.ReadLineFamilies(families);
        var marks = PlanarHatching.ClipLineFamilies(HatchConverter.ReadProfileRegion(region), kernelFamilies.AsSpan());
        return [.. marks.Select(HatchConverter.WriteMark)];
    }

    /// <summary>Returns the portable disk boundary for a representable dot diameter.</summary>
    /// <inheritdoc cref="PlanarHatching.CreateDotProfile" path="/returns"/>
    public static PlanarProfileRegionRecord? CreateDotProfile(Coordinate2 center, double diameter) =>
        PlanarHatching.CreateDotProfile(new(center.X, center.Y), diameter) is { } disk
            ? PlanarProfileConverter.ToRecord(disk)
            : null;
}
