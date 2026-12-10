// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/blend.rs::delete_fillet_chain. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Represents a solid with its fillet chain removed and the source IDs of the retained topology.</summary>
/// <param name="Body">The rebuilt portable body in canonical topology order.</param>
/// <param name="FaceSources">The input face ID for each face in <paramref name="Body"/>.</param>
/// <param name="EdgeSources">The unambiguous input edge ID for each edge in <paramref name="Body"/>, or
/// <see langword="null"/> for an edge whose identity has no unique source.</param>
public sealed record BrepRemovedFilletChainRecordResult(BrepRecord Body, ImmutableArray<BrepFaceId> FaceSources,
    ImmutableArray<BrepEdgeId?> EdgeSources);

public static partial class BrepOperations
{
    /// <summary>Removes a supported fillet chain using the largest effective tolerance of the selected faces.</summary>
    /// <param name="body">The source solid. Face and edge IDs refer to this record's tables.</param>
    /// <param name="faces">The distinct fillet faces in the chain, in either order for a two-face chain.</param>
    /// <param name="cancellationToken">Cancels before or after the continuation, and during input selection.</param>
    /// <returns>The rebuilt body and its source IDs, or <see langword="null"/> when fewer than two faces are supplied
    /// or the continuation cannot be certified at the selected tolerance.</returns>
    /// <remarks>The supported chain consists of both halves of a closed toroidal round between a hemisphere and its base
    /// plane. Each contact rail must have a positive stored tolerance. A face with zero stored tolerance uses the body's
    /// tolerance. A selection of fewer than two faces returns before its IDs or the tolerances are checked.
    /// The source record stays available unchanged.</remarks>
    /// <exception cref="ArgumentNullException">The source record is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A selected face ID is outside the source record.</exception>
    /// <exception cref="ArgumentException">The face selection contains a duplicate, the maximum effective tolerance is
    /// invalid, or the record fails topology validation.</exception>
    /// <exception cref="ArithmeticException">The portable geometry exceeds the available precision.</exception>
    /// <exception cref="NotSupportedException">The record has geometry without a supported representation.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static BrepRemovedFilletChainRecordResult? DeleteFilletChain(BrepRecord body, ReadOnlySpan<BrepFaceId> faces,
        CancellationToken cancellationToken = default) =>
        DeleteFilletChainCore(body, faces, tolerance: null, cancellationToken);

    /// <summary>Removes a supported chain of adjacent fillet faces from a new record.</summary>
    /// <param name="body">The source solid. Face and edge IDs refer to this record's tables.</param>
    /// <param name="faces">The distinct fillet faces in the chain, in either order for a two-face chain.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the managed continuation proof.</param>
    /// <param name="cancellationToken">Cancels before or after the continuation, and during input selection.</param>
    /// <returns>The rebuilt body and its source IDs, or <see langword="null"/> when fewer than two faces are supplied
    /// or the continuation cannot be certified.</returns>
    /// <remarks>The supported chain consists of both halves of a closed toroidal round between a hemisphere and its base
    /// plane. Each contact rail must have a positive stored tolerance. A selection of fewer than two faces returns
    /// before any face IDs or the tolerance are checked. The source record stays available unchanged.</remarks>
    /// <exception cref="ArgumentNullException">The source record is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid or a selected face ID is outside the source record.</exception>
    /// <exception cref="ArgumentException">The face selection contains a duplicate, or the record fails topology validation.</exception>
    /// <exception cref="ArithmeticException">The portable geometry exceeds the available precision.</exception>
    /// <exception cref="NotSupportedException">The record has geometry without a supported representation.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static BrepRemovedFilletChainRecordResult? DeleteFilletChain(BrepRecord body, ReadOnlySpan<BrepFaceId> faces,
        double tolerance, CancellationToken cancellationToken = default) =>
        DeleteFilletChainCore(body, faces, tolerance, cancellationToken);

    private static BrepRemovedFilletChainRecordResult? DeleteFilletChainCore(BrepRecord body, ReadOnlySpan<BrepFaceId> faces,
        double? tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(body);
        if (faces.Length < 2)
            return null;

        if (body.Faces.IsDefault)
            throw new ArgumentException("The source face table is missing.", nameof(body));
        var selected = new HashSet<BrepFaceId>();
        foreach (var face in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)face.Index >= (uint)body.Faces.Length)
                throw new ArgumentOutOfRangeException(nameof(faces));
            if (!selected.Add(face))
                throw new ArgumentException("Select each fillet face at most once.", nameof(faces));
        }
        if (tolerance is { } explicitTolerance && !(explicitTolerance > 0 && double.IsFinite(explicitTolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (tolerance is not { } proofTolerance)
        {
            proofTolerance = 0;
            foreach (var id in faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var faceTolerance = source.GetFace(id).Tolerance;
                proofTolerance = Math.Max(proofTolerance, faceTolerance > 0 ? faceTolerance : source.Tolerance);
            }
            if (!(proofTolerance > 0 && double.IsFinite(proofTolerance)))
                throw new ArgumentException("The selected faces require a finite positive effective tolerance.", nameof(body));
        }

        cancellationToken.ThrowIfCancellationRequested();
        if (!ExactRoundBuilder.TryRemoveRoundChainWithSources(source, faces, out var sharpened, out var faceSources,
                out var edgeSources, proofTolerance))
        {
            cancellationToken.ThrowIfCancellationRequested();
            return null;
        }
        cancellationToken.ThrowIfCancellationRequested();

        var part = BrepConverter.ToRecordWithRadialUses(sharpened).CreateCanonicalPart();
        return new(part.Record, [.. part.SourceFaces.Select(index => faceSources[index])],
            [.. part.SourceEdges.Select(SourceEdge)]);

        BrepEdgeId? SourceEdge(int index)
        {
            if ((uint)index >= (uint)edgeSources.Length)
                return null;
            var id = edgeSources[index];
            return (uint)id.Index < (uint)body.Edges.Length ? id : null;
        }
    }
}
