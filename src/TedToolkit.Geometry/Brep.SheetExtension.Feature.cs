// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::{one_face,runs_back_through_nothing}.

namespace TedToolkit.Geometry;

/// <summary>The three surface laws for continuing a sheet from a picked edge.</summary>
public enum SheetExtensionMode
{
    /// <summary>Continue the surface as itself.</summary>
    Natural,
    /// <summary>Run straight along the tangent at the selected edge.</summary>
    Tangent,
    /// <summary>Match curvature across the selected boundary.</summary>
    Curvature,
}

public sealed partial class Brep
{
    /// <summary>Extends a sheet using the feature's continuation law and checks for a return through the source.</summary>
    /// <param name="edge">An outer edge to extend.</param>
    /// <param name="distance">The positive finite extension in model units.</param>
    /// <param name="mode">The sheet extension law. Tangent generates straight rulings at the source boundary.</param>
    /// <param name="measure">The desired distance along the side or at its middle.</param>
    /// <param name="cancellationToken">Cancels the continuation or contact check.</param>
    /// <returns>The measured extension, its possible midpoint fallback and any applicable return check.</returns>
    /// <remarks>A proved transverse crossing rejects the proposed sheet. An inconclusive check keeps the
    /// sheet and sets <see cref="SheetExtensionReturnStatus.SelfCrossingUnchecked"/>. Planar trims and
    /// multiple-face paths use their own construction. Use <see cref="ExtendSheetMeasured"/> to select a
    /// spline continuation directly, including its reflected tangent mode.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The selected edge, distance, mode or measurement is invalid.</exception>
    /// <exception cref="ArgumentException">The edge does not belong to the selected outer boundary.</exception>
    /// <exception cref="NotSupportedException">The support or trim cannot be continued in this configuration.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepMeasuredSheetExtension ExtendSheetFeature(BrepEdgeId edge, double distance, SheetExtensionMode mode,
        SheetExtensionMeasure measure = SheetExtensionMeasure.AllAlong, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var continuation = mode switch
        {
            SheetExtensionMode.Natural => CertifiedSurfaceContinuation.Natural,
            SheetExtensionMode.Tangent => CertifiedSurfaceContinuation.Ruled,
            SheetExtensionMode.Curvature => CertifiedSurfaceContinuation.Curvature,
            _ => throw new ArgumentOutOfRangeException(nameof(mode)),
        };
        var growth = ExtendSheetMeasured(edge, distance, measure, continuation, cancellationToken);
        var result = growth.Result;
        if (result.Body is null || _faces.Length != 1 || IsPlanarSheetFace(_faces[0]))
            return growth;

        var check = CheckSheetExtensionReturn(edge, result, continuation, cancellationToken);
        if (check == SheetExtensionReturnStatus.Crossing)
            return new(new(CertifiedSurfaceExtensionStatus.CrossesSource) { ReturnCheck = check });
        return growth with { Result = result with { ReturnCheck = check } };
    }
}