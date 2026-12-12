// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/validation/assert_valid/edge.rs::radial_order.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct NativeSweepRadialStart(BrepEdgeUseReference Occurrence,
        bool CarrierIncreasing, bool CoedgeIncreasing);

    private NativeSweepRadialStart?[]? NativeSweepRadialStarts { get; init; }

    private Brep WithNativeSweepRadialStarts(NativeSweepRadialStart?[] starts)
    {
        if (starts.Length != _edges.Length)
            throw new ArgumentException("The native radial origins must match the edge table.", nameof(starts));
        return new(_vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance)
        {
            SweepRecordFaceOrder = SweepRecordFaceOrder,
            SweepRecordScalePlaneCharts = SweepRecordScalePlaneCharts,
            NativeSweepRadialStarts = (NativeSweepRadialStart?[])starts.Clone(),
        };
    }

    private static BrepEdgeRadialOrderCheck CheckNativeSweepRadialAngles(ReadOnlySpan<Vector3d> directions,
        int primary, bool coedgeIncreasing, Vector3d primaryTangent, bool stepOff)
    {
        // Test 9 reads the opposite coedge in each adjacent pair by following
        // Target -> Radial -> Mate around the ring. The last radial closes at the primary.
        const double effectiveZero = 1e-12;
        var stride = coedgeIncreasing ? -1 : 1;
        var previous = 0d;
        var haveNonzeroAngle = false;
        for (var i = 1; i <= directions.Length; i++)
        {
            var at = (primary + stride * i + directions.Length) % directions.Length;
            var angle = ProjectedAngle(primaryTangent, directions[primary], directions[at]) * (180 / Math.PI);
            if (angle < -effectiveZero)
                angle += 360;
            if (haveNonzeroAngle && angle <= effectiveZero)
                angle += 360;
            if (!haveNonzeroAngle && angle > 360 + effectiveZero)
            {
                angle -= 360;
                haveNonzeroAngle = Math.Abs(angle) > effectiveZero;
            }
            if (i > 1)
            {
                if (Math.Abs(angle) < effectiveZero && i == directions.Length)
                    angle = 360;
                if (!(angle > previous - effectiveZero))
                    return new(BrepEdgeRadialOrderStatus.OutOfOrder, stepOff, at, (previous - angle) * (Math.PI / 180));
                if (angle < -effectiveZero || angle > 360 + effectiveZero)
                    return new(BrepEdgeRadialOrderStatus.OutOfOrder, stepOff, at);
            }
            previous = angle;
        }
        return new(BrepEdgeRadialOrderStatus.Ordered, stepOff);
    }
}
