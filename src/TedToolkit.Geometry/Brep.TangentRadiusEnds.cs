// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the WR-668 tangent-end exception in topology/brep/validation/assert_valid/edge.rs
// and nurbs/b_spline_curve/p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // SolidCore b_spline_curve/p3.rs::assert_valid_with, tests 3 and 4 (SCX catalogue 139).
    private (bool Start, bool End) CheckCoincidentSplineEnds(BrepEdgeId id, BrepEdge edge, BSplineCurve curve,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!curve.IsClamped)
            return default;

        var controls = curve.ControlPoints;
        var startZero = EdgeValidationZero * (1 + controls[0].MaximumMagnitude);
        var endZero = EdgeValidationZero * (1 + controls[^1].MaximumMagnitude);
        var startCoincident = controls[1].OffsetFrom(controls[0]).Length <= startZero;
        var endCoincident = controls[^2].OffsetFrom(controls[^1]).Length <= endZero;
        if (!(startCoincident || endCoincident))
            return default;

        var bounds = Bounds3d.Empty;
        foreach (var point in controls)
        {
            cancellationToken.ThrowIfCancellationRequested();
            bounds = bounds.Include(point);
        }
        // SolidCore skips point-sized curves at the intersection tolerance of two system zones.
        if (bounds.MaximumLength <= Math.Max(2e-5, EdgeValidationZero * (1 + bounds.MaximumMagnitude)))
            return default;

        return (
            startCoincident && !IsPermittedCoincidentSplineEnd(id, edge, curve, SplineKnotSide.Right, startZero, cancellationToken),
            endCoincident && !IsPermittedCoincidentSplineEnd(id, edge, curve, SplineKnotSide.Left, endZero, cancellationToken));
    }

    private bool IsPermittedCoincidentSplineEnd(BrepEdgeId id, BrepEdge edge, BSplineCurve source, SplineKnotSide side,
        double scaledZero, CancellationToken cancellationToken)
    {
        try
        {
            if (!HasNonzeroSecondDerivativeAtEdgeEnd(edge, source, side, scaledZero))
                return false;

            var edgeEnd = side == SplineKnotSide.Right ? edge.Interval.Min : edge.Interval.Max;
            return BoundsPlanarOutline(id, cancellationToken) || AreIncidentTrimNormalsTangent(id, edgeEnd, cancellationToken);
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
        {
            return false;
        }
    }

    private bool BoundsPlanarOutline(BrepEdgeId id, CancellationToken cancellationToken)
    {
        var planes = new HashSet<BrepFaceId>();
        var hasOtherSupport = false;
        foreach (var occurrence in GetRadialEdgeUses(id))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (GetFace(occurrence.Face).Plane is not null)
                planes.Add(occurrence.Face);
            else
                hasOtherSupport = true;
        }
        // A sheet outline or a plane adjoining a curved support permits the zero-speed end.
        // Two distinct planes must satisfy the tangent-face rule.
        return planes.Count > 0 && (planes.Count == 1 || hasOtherSupport);
    }

    private static bool HasNonzeroSecondDerivativeAtEdgeEnd(BrepEdge edge, BSplineCurve source, SplineKnotSide side,
        double scaledZero)
    {
        var start = side == SplineKnotSide.Right;
        var curveEnd = start ? source.DomainStart : source.DomainEnd;
        var edgeEnd = start ? edge.Interval.Min : edge.Interval.Max;
        var domainWidth = source.DomainEnd - source.DomainStart;
        if (source.ControlPoints.Length < 3 || Math.Abs(curveEnd - edgeEnd) > EdgeValidationZero * (1 + domainWidth))
            return false;

        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        source.EvaluateDerivatives(curveEnd, derivatives, side);
        return derivatives[1].Length > scaledZero;
    }

    private double? ReadTangentRadiusStretch(BrepEdgeId id, BrepEdge edge, BSplineCurve source, BSplineCurve measured,
        SplineKnotSide side, double radiusTolerance, CancellationToken cancellationToken)
    {
        var start = side == SplineKnotSide.Right;
        var curveEnd = start ? source.DomainStart : source.DomainEnd;
        var domainWidth = source.DomainEnd - source.DomainStart;
        var edgeEnd = start ? edge.Interval.Min : edge.Interval.Max;
        var endControl = start ? source.ControlPoints[0] : source.ControlPoints[^1];
        var neighbor = start ? source.ControlPoints[1] : source.ControlPoints[^2];
        var scaledZero = EdgeValidationZero * (1 + endControl.MaximumMagnitude);
        if (neighbor.OffsetFrom(endControl).Length > scaledZero)
            return null;
        Span<Vector3d> jet = stackalloc Vector3d[3];
        try
        {
            if (!HasNonzeroSecondDerivativeAtEdgeEnd(edge, source, side, scaledZero) ||
                !AreIncidentTrimNormalsTangent(id, edgeEnd, cancellationToken))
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
