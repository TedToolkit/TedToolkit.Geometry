// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cylindrical translation of solidcore-ops/src/offset.rs::transform_face.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Translates the axis of a single cylindrical through-bore while holding its cap planes.</summary>
    /// <param name="body">The portable prism containing the bore.</param>
    /// <param name="face">The selected bore wall, in input record order.</param>
    /// <param name="displacement">The finite spatial translation in model units. Only its component perpendicular to the axis moves the bore.</param>
    /// <param name="cancellationToken">Cancels conversion, clearance checks and validation.</param>
    /// <returns>The result with the original topology IDs, or the input record for axial-only motion.</returns>
    /// <inheritdoc cref="Brep.TranslateCylindricalBore" path="/remarks|/exception"/>
    public static BrepRecord TranslateCylindricalBore(BrepRecord body, BrepFaceId face, Coordinate3 displacement,
        CancellationToken cancellationToken = default)
    {
        var (source, moved) = TranslateCylindricalBoreRecord(body, face, displacement, cancellationToken);
        return ReferenceEquals(source, moved) ? body : WriteTranslatedBore(moved);
    }

    /// <summary>Translates a through-bore and reports the direct face and edge sources in record order.</summary>
    /// <inheritdoc cref="TranslateCylindricalBore" path="/param|/remarks|/exception"/>
    /// <returns>The result and its source history. The selected wall is modified when its support moves.</returns>
    public static BrepHistoryResult TranslateCylindricalBoreWithHistory(BrepRecord body, BrepFaceId face,
        Coordinate3 displacement, CancellationToken cancellationToken = default)
    {
        var (source, moved) = TranslateCylindricalBoreRecord(body, face, displacement, cancellationToken);
        var changed = !ReferenceEquals(source, moved);
        var radial = WriteTranslatedBore(moved);
        ImmutableArray<BrepFaceHistory> faces = [.. Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceHistory(
            [BrepHistoryFaceOrigin.Face(0, i)], changed && i == face.Index ? BrepHistoryChange.Modified : BrepHistoryChange.Kept))];
        var edges = Enumerable.Range(0, body.Edges.Length).Select(i => new[] { i }).ToArray();
        return new(changed ? radial : body, BuildSingleOperandHistory(radial, faces, edges));
    }

    private static (Brep Source, Brep Moved) TranslateCylindricalBoreRecord(BrepRecord body, BrepFaceId face,
        Coordinate3 displacement, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        body.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var moved = source.TranslateCylindricalBore(face, new(displacement.X, displacement.Y, displacement.Z), cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        return (source, moved);
    }

    private static BrepRecord WriteTranslatedBore(Brep body)
    {
        var result = BrepConverter.ToRecordWithRadialUses(body);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        return result;
    }
}
