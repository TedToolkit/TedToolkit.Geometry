// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the offset constructor in SmHermiteCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct HermiteCurve3d
{
    /// <summary>Approximates a signed offset using a cubic with the displaced endpoint positions and tangent lines.</summary>
    /// <param name="planeNormal">The finite nonzero normal that selects the offset plane.</param>
    /// <param name="distance">The finite signed distance along tangent-cross-normal at the endpoints.</param>
    /// <param name="offset">The offset approximation on success, otherwise the default curve.</param>
    /// <returns>False when the normal, endpoint tangents, or cubic construction are degenerate or nonfinite.</returns>
    /// <remarks>The construction uses the midpoint of the offset model to adjust the handles. It is intended for planar curves.</remarks>
    public bool TryOffset(Vector3d planeNormal, double distance, out HermiteCurve3d offset)
    {
        offset = default;
        if (!double.IsFinite(distance) || !planeNormal.TryNormalizeDirection(out var normal))
            return false;
        if (distance == 0)
        {
            offset = this;
            return true;
        }

        if (!StartDerivative.TryNormalizeDirection(out var first) || !EndDerivative.TryNormalizeDirection(out var last) ||
            !first.Cross(normal).TryNormalizeDirection(out var outwardFirst) || !last.Cross(normal).TryNormalizeDirection(out var outwardLast) ||
            !TryGetBezierHandles(Start, StartDerivative, End, EndDerivative, 1, out var firstHandle, out var secondHandle))
            return false;

        var start = Start.Along(outwardFirst, distance);
        var end = End.Along(outwardLast, distance);
        var middle = secondHandle.OffsetFrom(firstHandle);
        var firstLength = StartDerivative.Divide(3).Length;
        var lastLength = EndDerivative.Divide(3).Length;
        var cross = last.Dot(outwardFirst);
        if (!middle.IsFinite || !double.IsFinite(firstLength + lastLength) ||
            !(firstLength >= Line3d.EffectiveZero && lastLength >= Line3d.EffectiveZero))
            return false;

        double startCorrection;
        double endCorrection;
        if (Math.Abs(cross) * lastLength < Line3d.EffectiveZero)
        {
            if (Math.Abs(middle.Dot(outwardFirst)) < Line3d.EffectiveZero)
                startCorrection = endCorrection = 0;
            else
            {
                var total = firstLength + lastLength;
                startCorrection = distance * (8 * (firstLength / total));
                endCorrection = distance * (8 * (lastLength / total));
            }
        }
        else
        {
            var sum = middle.Add(End.OffsetFrom(Start));
            var inverseCross = first.Dot(outwardLast);
            if (inverseCross == 0 || !sum.TryNormalizeDirection(out var center))
                return false;
            var directionChange = center.Scale(2).Subtract(first).Subtract(last);
            startCorrection = distance * (4 * directionChange.Dot(last) / inverseCross);
            endCorrection = distance * (-4 * directionChange.Dot(first) / cross);
        }

        var startDerivative = Adjust(StartDerivative, first, startCorrection);
        var endDerivative = Adjust(EndDerivative, last, endCorrection);
        if (!start.IsFinite || !end.IsFinite || !startDerivative.IsFinite || !endDerivative.IsFinite)
            return false;
        offset = new(start, startDerivative, end, endDerivative);
        return true;

        static Vector3d Adjust(Vector3d endpoint, Vector3d unit, double scale) => new(
            Math.FusedMultiplyAdd(unit.X, scale, endpoint.X), Math.FusedMultiplyAdd(unit.Y, scale, endpoint.Y),
            Math.FusedMultiplyAdd(unit.Z, scale, endpoint.Z));
    }
}
