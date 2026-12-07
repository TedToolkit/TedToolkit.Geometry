// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the WR-668 tangent-end exception in topology/brep/validation/assert_valid/edge.rs
// and nurbs/b_spline_curve/p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private double? ReadTangentRadiusStretch(BrepEdgeId id, BrepEdge edge, BSplineCurve source, BSplineCurve measured,
        SplineKnotSide side, double radiusTolerance, CancellationToken cancellationToken)
    {
        var start = side == SplineKnotSide.Right;
        var curveEnd = start ? source.DomainStart : source.DomainEnd;
        var domainWidth = source.DomainEnd - source.DomainStart;
        var edgeEnd = start ? edge.Interval.Min : edge.Interval.Max;
        if (source.ControlPoints.Length < 3 || Math.Abs(curveEnd - edgeEnd) > EdgeValidationZero * (1 + domainWidth))
            return null;
        var endControl = start ? source.ControlPoints[0] : source.ControlPoints[^1];
        var neighbor = start ? source.ControlPoints[1] : source.ControlPoints[^2];
        var scaledZero = EdgeValidationZero * (1 + endControl.MaximumMagnitude);
        if (neighbor.OffsetFrom(endControl).Length > scaledZero)
            return null;
        Span<Vector3d> jet = stackalloc Vector3d[3];
        try
        {
            source.EvaluateDerivatives(curveEnd, jet[..2], side);
            if (jet[1].Length <= scaledZero || !AreIncidentTrimNormalsTangent(id, edgeEnd, cancellationToken))
                return null;
            measured.EvaluateDerivatives(curveEnd, jet, side);
            var len = jet[1].Length;
            var cross = jet[1].Cross(jet[2]).Length;
            if (!(len > 0 && cross > EdgeValidationZero * len * len))
                return null;
            var stretch = radiusTolerance * cross / (2 * len * len * len);
            if (!(stretch > 0 && stretch < domainWidth))
                return null;
            var probe = start ? curveEnd + stretch : curveEnd - stretch;
            if (probe == curveEnd)
                return null;
            measured.EvaluateDerivatives(probe, jet[..2], side);
            var radius = BSplineCurve.RadiusFromDerivatives(jet[0], jet[1]);
            return Math.Abs(radius - radiusTolerance) <= .5 * radiusTolerance ? stretch : null;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
        {
            return null;
        }
    }

    private bool AreIncidentTrimNormalsTangent(BrepEdgeId edge, double parameter, CancellationToken cancellationToken)
    {
        var count = 0;
        var reference = default(Vector3d);
        var limit = Math.Sin(Math.PI / 360);
        foreach (var occurrence in GetRadialEdgeUses(edge))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (face, trim, _) = RequireFaceEdgeUse(occurrence, new(occurrence.Face, false), parameter);
            if (trim.ParameterCurve is not { } pcurve)
                continue;
            var uv = pcurve.Evaluate(Math.Clamp(parameter, pcurve.DomainStart, pcurve.DomainEnd), SplineKnotSide.Left);
            if (!TryReadBinormalNormal(face, new(uv.X, uv.Y), reversed: false, out var normal) ||
                count != 0 && reference.Cross(normal).Length > limit)
                return false;
            if (count == 0)
                reference = normal;
            count++;
        }
        return count >= 2;
    }
}
