// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic subset of solidcore-ops/src/hlr.rs::silhouettes.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A planar silhouette and its first source face in portable index order.</summary>
/// <param name="Face">The freeform face or the first face on the shared supporting surface.</param>
/// <param name="Geometry">The projected geometry in the portable frame.</param>
public sealed record ProjectedFaceSilhouetteRecord(BrepFaceId Face, PlanarCurvePieceRecord Geometry)
{
    /// <inheritdoc cref="BrepProjectedFaceSilhouette.MaximumSampledDeviation"/>
    public double? MaximumSampledDeviation { get; init; }
}

/// <summary>Projected face silhouettes and the indices of excluded faces.</summary>
/// <param name="Curves">The trimmed silhouette curves.</param>
/// <param name="UnsupportedFaces">The faces excluded from the search.</param>
public sealed record ProjectedFaceSilhouettesRecord(ImmutableArray<ProjectedFaceSilhouetteRecord> Curves,
    ImmutableArray<BrepFaceId> UnsupportedFaces);

public static partial class BrepOperations
{
    /// <summary>Projects trimmed analytic face silhouettes from a portable body.</summary>
    /// <param name="body">The portable body.</param>
    /// <param name="frame">The orthographic projection frame.</param>
    /// <param name="cancellationToken">Cancels conversion and silhouette clipping.</param>
    /// <returns>The projected silhouettes and the faces excluded from the search.</returns>
    /// <inheritdoc cref="Brep.ProjectFaceSilhouettes(Frame3d, CancellationToken)" path="/exception"/>
    public static ProjectedFaceSilhouettesRecord ProjectFaceSilhouettes(BrepRecord body, FrameRecord frame,
        CancellationToken cancellationToken = default) =>
        ProjectFaceSilhouettes(body, frame, includeFreeform: false, cancellationToken);

    /// <summary>Projects trimmed orthographic silhouettes with optional freeform spline contours.</summary>
    /// <param name="body">The portable body.</param>
    /// <param name="frame">The orthographic projection frame.</param>
    /// <param name="includeFreeform">Whether to trace contours of unrecognized spline supports in their UV charts.</param>
    /// <param name="cancellationToken">Cancels conversion, contour tracing, and clipping.</param>
    /// <returns>The projected silhouettes and the faces excluded from the search.</returns>
    /// <inheritdoc cref="Brep.ProjectFaceSilhouettes(Frame3d, bool, CancellationToken)" path="/remarks|/exception"/>
    public static ProjectedFaceSilhouettesRecord ProjectFaceSilhouettes(BrepRecord body, FrameRecord frame,
        bool includeFreeform, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var result = BrepConverter.ToKernel(body).ProjectFaceSilhouettes(FrameConverter.ToKernel(frame), includeFreeform, cancellationToken);
        return new([.. result.Curves.Select(curve => new ProjectedFaceSilhouetteRecord(curve.Face,
            PlanarProfileConverter.ToRecord(curve.Geometry)) { MaximumSampledDeviation = curve.MaximumSampledDeviation })],
            result.UnsupportedFaces);
    }
}
