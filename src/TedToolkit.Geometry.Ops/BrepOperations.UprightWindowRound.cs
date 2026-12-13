// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the selected window rim round of SolidCore #23151.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundUprightWindowSelection(BrepRecord body,
        Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds is not [var first, var second] || first.Radius != second.Radius || body.Faces.IsDefaultOrEmpty ||
            body.Edges[first.Edge.Index] is not { Curve: SplineCurveRecord { Degree: >= 3 and <= 6 },
                StartVertex: int start, EndVertex: int end } || start == end ||
            body.Edges[second.Edge.Index] is not { Curve: SplineCurveRecord { Degree: >= 3 and <= 6 },
                StartVertex: int otherStart, EndVertex: int otherEnd } ||
            (start, end) != (otherStart, otherEnd) && (start, end) != (otherEnd, otherStart))
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            source ??= BrepConverter.ToKernel(body, validateTopology: true);
            var tolerance = Math.Min(4e-5, 4 * source.Tolerance);
            if (!ExactRoundBuilder.TryPrepareUprightWindowRimMitres(source, rounds, tolerance, out var prepared,
                    cancellationToken) ||
                !ExactRoundBuilder.TryReadUprightWindowRails(source, prepared, tolerance, cancellationToken,
                    out var rails, out var trims) ||
                !source.TryAssembleUprightWindowRound(prepared, rails, trims, tolerance, cancellationToken,
                    out var rounded, out var faces) || rounded is null)
                return null;

            var record = BrepConverter.ToRecordWithRadialUses(rounded);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var reimported = BrepConverter.ToKernel(record, validateTopology: true);
            if (!reimported.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !reimported.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;

            return (record, [.. faces]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
