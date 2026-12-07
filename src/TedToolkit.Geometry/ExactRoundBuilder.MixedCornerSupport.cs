// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the side support in blend/fillet_corner/topology/mixed_3x2.rs and the distance rule in topology/nx1_end.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The side support prepared for the rail crossings of a mixed round corner.</summary>
/// <param name="Face">The original face shared by the side edge and the crossing round.</param>
/// <param name="Distance">The requested extension in model units.</param>
/// <param name="Geometry">The continued geometry, its source domain, and the per-side evidence.</param>
public sealed record MixedCornerSupportExtension(BrepFaceId Face, double Distance, CertifiedSurfaceSidesExtension Geometry);

public static partial class ExactRoundBuilder
{
    private const double CornerExtensionScale = 7.5;

    /// <summary>Extends the side support of a mixed corner for a constant-radius or constant-distance rail.</summary>
    /// <param name="body">The original unrounded body.</param>
    /// <param name="roles">The side and round edges in that body.</param>
    /// <param name="extendingSize">The positive radius or chord distance of the extending round.</param>
    /// <param name="support">The continued side support on success.</param>
    /// <param name="secondRadius">An optional second nonnegative offset radius of the extending round.</param>
    /// <param name="cancellationToken">Cancels preparation and the extension.</param>
    /// <returns>True when the original face resolves and its continuation succeeds.</returns>
    /// <remarks>The requested distance is 7.5 times the larger supplied size. All natural sides are requested
    /// with tangent continuation. The body keeps its original geometry and trims.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A size is nonfinite or outside its allowed range.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static bool TryPrepareMixedCornerSupport(Brep body, MixedCornerSideRoles roles, double extendingSize,
        [NotNullWhen(true)] out MixedCornerSupportExtension? support, double secondRadius = 0,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(extendingSize > 0 && double.IsFinite(extendingSize)))
            throw new ArgumentOutOfRangeException(nameof(extendingSize));
        if (!(secondRadius >= 0 && double.IsFinite(secondRadius)))
            throw new ArgumentOutOfRangeException(nameof(secondRadius));
        return TryContinueMixedCornerSupport(body, roles, Math.Max(extendingSize, secondRadius), out support, cancellationToken);
    }

    /// <summary>Extends the side support using the radius of the extending round at the corner.</summary>
    /// <param name="body">The original unrounded body.</param>
    /// <param name="roles">The side and round edges in that body.</param>
    /// <param name="extendingRadiusLaw">The extending round's radius law in intrinsic edge start-to-end order.</param>
    /// <param name="support">The continued side support on success.</param>
    /// <param name="cancellationToken">Cancels preparation and the extension.</param>
    /// <returns>True when the extending radius is positive at the vertex and the side support can be continued.</returns>
    /// <exception cref="ArgumentNullException">The body or the radius law is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static bool TryPrepareMixedCornerSupport(Brep body, MixedCornerSideRoles roles, SplineRadiusLaw extendingRadiusLaw,
        [NotNullWhen(true)] out MixedCornerSupportExtension? support, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(extendingRadiusLaw);
        cancellationToken.ThrowIfCancellationRequested();
        support = null;
        if ((uint)roles.ExtendingRound.Index >= (uint)body.Edges.Length)
            return false;
        var edge = body.GetEdge(roles.ExtendingRound);
        var radius = edge.StartVertex == roles.Vertex ? extendingRadiusLaw.Start : extendingRadiusLaw.End;
        return TryContinueMixedCornerSupport(body, roles, radius, out support, cancellationToken);
    }

    private static bool TryContinueMixedCornerSupport(Brep body, MixedCornerSideRoles roles, double size,
        [NotNullWhen(true)] out MixedCornerSupportExtension? support, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        support = null;
        var distance = CornerExtensionScale * size;
        if (!(distance > 0 && double.IsFinite(distance)) ||
            !TryReadMixedCornerFaces(body, roles, out var face, out _))
            return false;
        try
        {
            var continuation = Brep.ContinueCornerFaceSupport(body.GetFace(face), distance, cancellationToken);
            if (continuation.Failure.HasValue)
                return false;
            support = new(face, distance, continuation);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadMixedCornerFaces(Brep body, MixedCornerSideRoles roles,
        out BrepFaceId sideFace, out BrepFaceId roundFace)
    {
        sideFace = roundFace = default;
        if (roles.SideEdge == roles.CrossingRound ||
            roles.ExtendingRound == roles.CrossingRound || roles.SideEdge == roles.ExtendingRound ||
            (uint)roles.Vertex.Index >= (uint)body.Vertices.Length ||
            (uint)roles.SideEdge.Index >= (uint)body.Edges.Length ||
            (uint)roles.CrossingRound.Index >= (uint)body.Edges.Length ||
            (uint)roles.ExtendingRound.Index >= (uint)body.Edges.Length ||
            !Touches(body.GetEdge(roles.SideEdge), roles.Vertex) ||
            !Touches(body.GetEdge(roles.CrossingRound), roles.Vertex) ||
            !Touches(body.GetEdge(roles.ExtendingRound), roles.Vertex) ||
            !TryReadSector(body, roles.SideEdge, out var side) || !TryReadSector(body, roles.CrossingRound, out var crossing) ||
            !TryReadSector(body, roles.ExtendingRound, out var extending))
            return false;
        return TryCommonFace(side, crossing, out sideFace) && TryCommonFace(side, extending, out roundFace) &&
            sideFace != roundFace;
    }
}
