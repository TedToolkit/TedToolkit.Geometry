// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/offset.rs::transform_face for convex planar records.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Moves one planar support of a convex solid and trims its neighbors to meet it.</summary>
    /// <param name="body">The source solid record.</param>
    /// <param name="face">The selected face in record order.</param>
    /// <param name="translation">The finite displacement applied after rotation, in model units.</param>
    /// <param name="pivot">A finite point on the rotation line.</param>
    /// <param name="axis">The finite nonzero direction of the rotation line.</param>
    /// <param name="angleRadians">The signed rotation angle in radians.</param>
    /// <param name="tolerance">The positive finite modeling tolerance, or the body's tolerance.</param>
    /// <param name="cancellationToken">Cancels conversion, validation and reconstruction.</param>
    /// <returns>The moved solid, or the original record when the support is invariant.</returns>
    /// <inheritdoc cref="Brep.TransformPlanarFace" path="/remarks|/exception"/>
    public static BrepRecord TransformPlanarFace(BrepRecord body, BrepFaceId face, Coordinate3 translation,
        Coordinate3 pivot, Coordinate3 axis, double angleRadians, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        var (source, transformed, _, _) = TransformPlanarFaceRecord(body, face, translation, pivot, axis, angleRadians,
            tolerance, cancellationToken);
        return ReferenceEquals(source, transformed) ? body : WriteTransformedPlanarFace(transformed);
    }

    /// <summary>Moves one planar support and reports the exact source faces and edges.</summary>
    /// <inheritdoc cref="TransformPlanarFace" path="/param|/remarks|/exception"/>
    /// <returns>The result body with its source history. The selected face is marked modified only when its support moves.</returns>
    public static BrepHistoryResult TransformPlanarFaceWithHistory(BrepRecord body, BrepFaceId face, Coordinate3 translation,
        Coordinate3 pivot, Coordinate3 axis, double angleRadians, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        var (source, transformed, faceSources, edgeSources) = TransformPlanarFaceRecord(body, face, translation, pivot, axis,
            angleRadians, tolerance, cancellationToken);
        var changed = !ReferenceEquals(source, transformed);
        var radial = WriteTransformedPlanarFace(transformed);
        ImmutableArray<BrepFaceHistory> faces = [.. faceSources.Select(origins => new BrepFaceHistory(
            [BrepHistoryFaceOrigin.Face(0, origins[0])], changed && origins[0] == face.Index
                ? BrepHistoryChange.Modified : BrepHistoryChange.Kept))];
        return new(changed ? radial : body, BuildSingleOperandHistory(radial, faces, edgeSources));
    }

    private static (Brep Source, Brep Result, int[][] FaceSources, int[][] EdgeSources) TransformPlanarFaceRecord(
        BrepRecord body, BrepFaceId face, Coordinate3 translation, Coordinate3 pivot, Coordinate3 axis, double angleRadians,
        double? tolerance, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        body.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var (result, faceSources, edgeSources) = source.TransformPlanarFaceWithSources(face, new(translation.X, translation.Y, translation.Z),
            new(pivot.X, pivot.Y, pivot.Z), new(axis.X, axis.Y, axis.Z), angleRadians, tolerance, cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        return (source, result, faceSources, edgeSources);
    }

    private static BrepRecord WriteTransformedPlanarFace(Brep body)
    {
        var result = BrepConverter.ToRecordWithRadialUses(body);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        return result;
    }
}
