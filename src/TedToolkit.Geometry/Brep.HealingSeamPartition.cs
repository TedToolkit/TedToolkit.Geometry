// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the missing-seam queue in heal/heal_data/p3.rs::fix_split_face_at_seams.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The missing seams and additional patches for one attempted face.</summary>
/// <param name="Face">The attempted face. A successful edit retains this ID for one patch.</param>
/// <param name="Missing">The missing seam directions at the time of the attempt.</param>
/// <param name="AddedFaces">The additional patches on success, or an empty array when the edit was refused.</param>
public readonly record struct BrepFaceSeamPartition(BrepFaceId Face, SurfaceSeamDirections Missing,
    ImmutableArray<BrepFaceId> AddedFaces);

/// <summary>The resulting snapshot and the outcome of each missing-seam face attempt.</summary>
/// <param name="Body">The body with successful face partitions.</param>
/// <param name="Attempts">Attempts in reverse input face order.</param>
public sealed record BrepSeamPartitionResult(Brep Body, ImmutableArray<BrepFaceSeamPartition> Attempts);

public sealed partial class Brep
{
    /// <summary>Partitions faces along missing periodic seams and inserts shared seam edges.</summary>
    /// <param name="cancellationToken">Cancels face diagnosis or topology editing.</param>
    /// <returns>The edited body and the outcome for every attempted face.</returns>
    /// <remarks>Faces with an initial missing seam are revisited in reverse order. Each partition is
    /// published only when all its patches resolve the requested directions. An unsupported face
    /// leaves the previous snapshot in place. Boundary subdivisions can also update adjoining faces.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepSeamPartitionResult RepairMissingFaceSeams(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var pending = new List<BrepFaceId>();
        for (var index = _faces.Length - 1; index >= 0; index--)
        {
            var face = new BrepFaceId(index);
            if (CheckHealingSeams(face, cancellationToken).Missing != SurfaceSeamDirections.None)
                pending.Add(face);
        }

        var body = this;
        var attempts = ImmutableArray.CreateBuilder<BrepFaceSeamPartition>(pending.Count);
        foreach (var face in pending)
        {
            var check = body.CheckHealingSeams(face, cancellationToken);
            if (check.Missing == SurfaceSeamDirections.None)
                continue;
            var added = ImmutableArray<BrepFaceId>.Empty;
            if ((check.Missing & check.Unmeasured) == SurfaceSeamDirections.None &&
                body.TryRepairMissingFaceSeams(face, check.Missing, out var candidate, out var partitions, cancellationToken))
            {
                body = candidate;
                added = [.. partitions];
            }
            attempts.Add(new(face, check.Missing, added));
        }
        return new(body, attempts.ToImmutable());
    }

    private bool TryRepairMissingFaceSeams(BrepFaceId face, SurfaceSeamDirections missing, out Brep body,
        out BrepFaceId[] partitions, CancellationToken cancellationToken)
    {
        body = this;
        partitions = [];
        try
        {
            Brep candidate;
            BrepFaceId[] added;
            var cut = missing == SurfaceSeamDirections.Both
                ? TryPartitionFaceAtPeriodicSeams(face, out candidate, out added, cancellationToken)
                : TryPartitionFaceAtPeriodicSeam(face, missing == SurfaceSeamDirections.U ? SurfaceParameterAxis.U : SurfaceParameterAxis.V,
                    out candidate, out added, cancellationToken);
            if (!cut || !Resolved(face) || added.Any(patch => !Resolved(patch)))
                return false;
            body = candidate;
            partitions = added;
            return true;

            bool Resolved(BrepFaceId patch)
            {
                var check = candidate.CheckFaceSeams(patch, cancellationToken: cancellationToken);
                return ((check.Missing | check.Crossed | check.Unmeasured) & missing) == SurfaceSeamDirections.None;
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }
}
