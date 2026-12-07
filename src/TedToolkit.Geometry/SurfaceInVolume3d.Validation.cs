// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the contained geometry checks in SolidCore's surface/surface/assert_valid/wrapped.rs.

namespace TedToolkit.Geometry;

/// <summary>The result of checking an embedded surface's source geometry.</summary>
public enum EmbeddedSurfaceSourceStatus
{
    /// <summary>The available geometry checks passed.</summary>
    Valid,
    /// <summary>A geometry check failed.</summary>
    Invalid,
    /// <summary>The source kind or evaluation precision does not support the checks.</summary>
    Unmeasured,
}

/// <summary>The independent source and volume findings for an embedded surface.</summary>
/// <param name="SourceStatus">The outcome of checking the retained source surface.</param>
/// <param name="VolumeFindings">Failed stage checks on the applied volume map.</param>
public readonly record struct EmbeddedSurfaceGeometryCheck(EmbeddedSurfaceSourceStatus SourceStatus,
    ReadOnlyMemory<VolumeMapGeometryFinding> VolumeFindings)
{
    /// <summary>Whether both the source and the applied volume passed their checks.</summary>
    public bool IsValid => SourceStatus == EmbeddedSurfaceSourceStatus.Valid && VolumeFindings.IsEmpty;
}

public sealed partial class SurfaceInVolume3d
{
    /// <summary>Checks the source surface and the applied volume map.</summary>
    /// <param name="cancellationToken">Cancels the source geometry checks.</param>
    /// <returns>A source status and the findings for every stage of the applied volume.</returns>
    /// <remarks>Uses the natural geometry of spline sources and the retained rectangle for an affine plane.
    /// A nested embedded surface checks its own source and volume.</remarks>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public EmbeddedSurfaceGeometryCheck CheckGeometry(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        EmbeddedSurfaceSourceStatus source;
        try
        {
            source = CheckSource(cancellationToken);
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            source = EmbeddedSurfaceSourceStatus.Unmeasured;
        }
        return new(source, Volume.CheckGeometry());
    }

    private EmbeddedSurfaceSourceStatus CheckSource(CancellationToken cancellationToken)
    {
        switch (Source)
        {
            case BSplineSurface spline:
                return FromCheck(spline.CheckSurfaceGeometry(cancellationToken: cancellationToken) == SplineSurfaceGeometryIssues.None);
            case PlanarSurface3d plane:
                return FromCheck(plane.CheckGeometry(Domain) == PlanarSurfaceGeometryIssues.None);
            case SurfaceInVolume3d embedded:
                var result = embedded.CheckGeometry(cancellationToken);
                return result.VolumeFindings.IsEmpty ? result.SourceStatus : EmbeddedSurfaceSourceStatus.Invalid;
            default:
                return EmbeddedSurfaceSourceStatus.Unmeasured;
        }

        static EmbeddedSurfaceSourceStatus FromCheck(bool passes) =>
            passes ? EmbeddedSurfaceSourceStatus.Valid : EmbeddedSurfaceSourceStatus.Invalid;
    }
}
