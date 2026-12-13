// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the ordinary single-edge retry in solidcore-ops/tests/tangent_rollover.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundCylinderRetrySelection(BrepRecord body,
        Brep? source, BrepEdgeRound round, CancellationToken cancellationToken)
    {
        if (body.Faces.IsDefaultOrEmpty || body.Edges[round.Edge.Index] is not
                { Curve: SplineCurveRecord or HomogeneousSplineCurveRecord, CurveLabel: null } ||
            !body.Faces.Any(face => face is { SurfaceLabel: CylinderSurfaceRecord }) ||
            !body.Faces.Any(face => face is { SurfaceLabel: SphereSurfaceRecord }))
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            source ??= BrepConverter.ToKernel(body, validateTopology: true);
            var budget = Math.Min(1e-6, source.Tolerance / 10);
            if (!ExactRoundBuilder.TryInsertSelectedCylinderRetryRound(source, round, budget, cancellationToken,
                    out var rounded, out var added))
                return null;

            var record = BrepConverter.ToRecordWithRadialUses(rounded);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var read = BrepConverter.ToKernel(record, validateTopology: true);
            if (!read.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !read.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;
            cancellationToken.ThrowIfCancellationRequested();
            return (record, added);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
