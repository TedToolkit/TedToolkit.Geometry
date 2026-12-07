// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the gusset support and prepared records in SolidCore's solidcore-convert/src/frame.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts exact gusset support material and placement records.</summary>
public static class GussetConverter
{
    /// <summary>Copies the support material and its full row-vector matrices.</summary>
    public static GussetSupportRecord ToRecord(GussetSupport3d support)
    {
        ArgumentNullException.ThrowIfNull(support);
        var frames = support.Frames;
        return new(new(Write(frames.Plane), Write(frames.Source), WriteMatrix(frames.ToSource), WriteMatrix(frames.ToAuthor),
            frames.Tolerance), [.. support.Regions.Select(PlanarProfileConverter.ToRecord)]);
    }

    /// <summary>Validates the captured frames and restores the exact support regions.</summary>
    public static GussetError ToKernel(GussetSupportRecord record, out GussetSupport3d? support)
    {
        ArgumentNullException.ThrowIfNull(record);
        support = null;
        if (!TryReadFrames(record.Frames, out var frames))
            return GussetError.InvalidFrames;
        if (record.Regions.IsDefaultOrEmpty)
            return GussetError.NoMaterial;
        try
        {
            return GussetSupport3d.Create(frames, [.. record.Regions.Select(PlanarProfileConverter.ToKernel)], out support);
        }
        catch (ArgumentException)
        {
            return GussetError.InvalidBoundary;
        }
    }

    /// <summary>Copies the validated plate returned after both contacts qualify.</summary>
    public static PreparedGussetRecord ToRecord(GussetGeometryPlan plan) =>
        new(Write(plan.Plane), PlanarProfileConverter.ToRecord(plan.Profile), plan.Start, plan.End);

    internal static bool TryReadFrames(GussetSupportFramesRecord value, out GussetSupportFrames3d frames)
    {
        frames = default;
        if (value.ToSource.IsDefault || value.ToAuthor.IsDefault || value.ToSource.Length != 16 || value.ToAuthor.Length != 16 ||
            !TryReadFrame(value.Plane, out var plane) || !TryReadFrame(value.Source, out var source))
            return false;
        var result = new GussetSupportFrames3d(plane, source, Transform3d.FromRowVectorMatrix(value.ToSource.AsSpan()),
            Transform3d.FromRowVectorMatrix(value.ToAuthor.AsSpan()), value.Tolerance);
        if (!GussetSupport3d.HasFiniteFrames(result))
            return false;
        frames = result;
        return true;
    }

    internal static bool TryReadFrame(FrameRecord value, out Frame3d frame) =>
        Frame3d.TryReadOrthonormalAxes(Read(value.Origin), ReadVector(value.XAxis), ReadVector(value.YAxis), out frame);

    private static ImmutableArray<double> WriteMatrix(Transform3d map)
    {
        Span<double> matrix = stackalloc double[16];
        map.CopyRowVectorMatrixTo(matrix);
        return [.. matrix];
    }
}
