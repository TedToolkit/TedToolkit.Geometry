// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the equal-setback straight chamfer and bridge cut refusal in SolidCore WR-696.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Chamfers one open edge with equal setbacks on its two supports.</summary>
    /// <param name="body">The source manifold solid.</param>
    /// <param name="edge">The selected edge in the source record.</param>
    /// <param name="setback">The finite positive setback on each support in model units.</param>
    /// <param name="chamfered">The validated portable result on success.</param>
    /// <param name="chamferFace">The new chamfer face in the result on success.</param>
    /// <param name="refusal">The cut-through diagnosis and verified retry setback for a proved bridge, otherwise null.</param>
    /// <param name="cancellationToken">Cancels construction and verification.</param>
    /// <returns>True when the chamfer fits and the result survives strict record validation.</returns>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or setback is invalid.</exception>
    /// <exception cref="ArgumentException">The source record cannot be converted into a valid B-rep.</exception>
    /// <exception cref="NotSupportedException">The source record contains unsupported geometry.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryChamferOpenEdge(BrepRecord body, BrepEdgeId edge, double setback,
        [NotNullWhen(true)] out BrepRecord? chamfered, out BrepFaceId chamferFace, out BrepChamferCutsThePartRefusal? refusal,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        if (!(setback > 0 && double.IsFinite(setback)))
            throw new ArgumentOutOfRangeException(nameof(setback));
        BrepConverter.ValidateRecord(body);
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));

        chamfered = null;
        chamferFace = default;
        var stock = BrepConverter.ToKernel(body, validateTopology: true);
        if (!ExactRoundBuilder.TryInsertOpenChamfer(stock, edge, setback, out var candidate, out var face, out refusal,
                cancellationToken: cancellationToken))
            return false;

        try
        {
            var record = BrepConverter.ToRecordWithRadialUses(candidate);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var restored = BrepConverter.ToKernel(record, validateTopology: true);
            if (!restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !restored.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward || restored.GetMaterialCensus() != (1, 0))
                return false;

            cancellationToken.ThrowIfCancellationRequested();
            chamfered = record;
            chamferFace = face;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return false;
        }
    }
}
