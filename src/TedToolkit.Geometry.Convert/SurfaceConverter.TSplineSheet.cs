// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts doc/src/tspline_surface.rs::{from_local,check_size,local_spline,sheet}.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

public static partial class SurfaceConverter
{
    /// <summary>Captures an authored T-spline sheet for replay at its original placement.</summary>
    /// <param name="localCage">The unplaced cage, including its frame controls.</param>
    /// <param name="placement">The proper rigid frame taking local points into the component.</param>
    /// <returns>The editable cage with a separate placement.</returns>
    public static TSplineSheetDefinitionRecord ToSheetDefinition(TSplineSurface3d localCage, Transform3d placement)
    {
        ArgumentNullException.ThrowIfNull(localCage);
        TSplineSurface3d.RequireFeaturePlacement(placement);
        localCage.RequireEditableCage();
        return new(WriteTSpline(localCage), Write(placement.Origin), Write(placement.XAxis),
            Write(placement.YAxis), Write(placement.ZAxis));
    }

    /// <summary>Checks a saved sheet and recovers its editable local controls and placement.</summary>
    /// <param name="definition">The portable sheet with its complete local control net.</param>
    /// <returns>A local cage and the transform to supply to placed picks and sheet construction.</returns>
    /// <exception cref="ArgumentException">The frame, grid, controls, weights or edge runs are invalid.</exception>
    public static (TSplineSurface3d LocalCage, Transform3d Placement) ReadSheetDefinition(TSplineSheetDefinitionRecord definition)
    {
        ArgumentNullException.ThrowIfNull(definition);
        var placement = new Transform3d(Read(definition.Origin), ReadVector(definition.XAxis),
            ReadVector(definition.YAxis), ReadVector(definition.ZAxis));
        TSplineSurface3d.RequireFeaturePlacement(placement);

        var net = definition.LocalCage;
        // Reject oversized authored data before allocating the kernel grid. Portable
        // kernel surfaces also carry higher degrees and much larger tensor frames.
        if (net is null || net.DegreeU is not (1 or 3) || net.DegreeV is not (1 or 3) ||
            net.KnotsU.IsDefaultOrEmpty || net.KnotsV.IsDefaultOrEmpty || net.KnotsU.Length > 1024 || net.KnotsV.Length > 1024 ||
            net.Controls.IsDefaultOrEmpty || net.Controls.Length > 16_384 || net.Runs.IsDefaultOrEmpty || net.Runs.Length > 32_768 ||
            net.Weights.IsDefaultOrEmpty || net.Weights.Length != net.Controls.Length)
            throw new ArgumentException("Invalid editable T-spline dimensions.", nameof(definition));

        foreach (var point in net.Controls)
            if (!(Math.Abs(point.X) <= 100_000 && Math.Abs(point.Y) <= 100_000 && Math.Abs(point.Z) <= 100_000))
                throw new ArgumentException("A saved local control is outside the editable coordinates.", nameof(definition));

        var cage = ReadTSpline(net);
        cage.RequireEditableCage();
        return (cage, placement);
    }

    /// <summary>Rebuilds the sheet from the local definition, applying its placement once.</summary>
    /// <param name="definition">The portable cage and its component frame.</param>
    /// <param name="tolerance">Optional nonnegative sheet tolerance.</param>
    /// <param name="cancellationToken">Cancels before reading the definition or during sheet construction.</param>
    /// <returns>The placed sheet, including its original parameter chart.</returns>
    public static Brep RebuildTSplineSheet(TSplineSheetDefinitionRecord definition, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var (local, frame) = ReadSheetDefinition(definition);
        return BrepPrimitives.CreatePlacedTSplineSheet(local, frame, tolerance, cancellationToken);
    }
}
