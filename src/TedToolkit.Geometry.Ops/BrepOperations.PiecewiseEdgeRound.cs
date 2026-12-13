// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts FilletSession::do_piecewise_merge and BlendFailure::FaceHasNoSurface in session/piecewise.rs.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Identifies an original face without a geometric support in a piecewise fillet request.</summary>
/// <param name="Face">The input face lacking both a spline surface and an affine plane.</param>
public sealed record BrepPiecewiseRoundMissingSurface(BrepFaceId Face);

public static partial class BrepOperations
{
    /// <summary>Rounds one convex right-angle box edge using the piecewise fillet merge.</summary>
    /// <param name="body">The unrounded solid with planar end caps perpendicular to the selected edge.</param>
    /// <param name="round">The selected edge and its positive radius in model units.</param>
    /// <param name="rounded">The imprinted, joined and classified solid on success.</param>
    /// <param name="fillet">The face contributed by the intermediate fillet sheet on success.</param>
    /// <param name="missingSurface">The first input face missing its surface, when that prevents the merge.</param>
    /// <param name="tolerance">A positive finite model-space tolerance for the four boundary imprints.</param>
    /// <param name="cancellationToken">Cancels the insertions, piecewise merge, or verification.</param>
    public static bool TryRoundEdgePiecewise(BrepRecord body, BrepEdgeRound round,
        [NotNullWhen(true)] out BrepRecord? rounded, out BrepFaceId fillet, out BrepPiecewiseRoundMissingSurface? missingSurface,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)round.Edge.Index >= (uint)body.Edges.Length) throw new ArgumentOutOfRangeException(nameof(round));
        if (!(round.Radius > 0 && double.IsFinite(round.Radius))) throw new ArgumentOutOfRangeException(nameof(round));
        if (!(tolerance > 0 && double.IsFinite(tolerance))) throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        rounded = null;
        fillet = default;
        missingSurface = null;
        for (var i = 0; i < body.Faces.Length; ++i)
            if (body.Faces[i] is { Surface: null, Plane: null })
            {
                missingSurface = new(new(i));
                return false;
            }
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (source.RoundBoxEdgePiecewise(round, tolerance, cancellationToken, out var band) is not { } built)
            return false;
        var result = BrepConverter.ToRecordWithRadialUses(built);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(result, validateTopology: true);
        if (!restored.IsManifoldSolid || !restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !restored.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward) return false;
        rounded = result;
        fillet = band;
        return true;
    }
}
