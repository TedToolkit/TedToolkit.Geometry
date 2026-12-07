// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCompositeCurve::CreateOffsetsOfCurve in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Creates directional offsets of this spline with semicircular caps for an open two-sided offset.</summary>
    /// <param name="normal">A finite nonzero reference normal for the offset.</param>
    /// <param name="distance">A finite signed offset distance. A negative value swaps a single requested side.</param>
    /// <param name="sides">The left side, right side, or both sides relative to increasing curve parameters.</param>
    /// <param name="trim">Whether to split intersections and remove retrograde and forbidden pieces.</param>
    /// <param name="tolerance">A finite positive model-space tolerance for joints and splitting.</param>
    /// <returns>The surviving exact offset pieces in processing order, with their original parameter intervals and sources.</returns>
    /// <remarks>
    /// With both sides selected, right precedes left. Open curves at nonzero distance add the start cap and then the end cap,
    /// both traversed from right to left. At a stationary offset endpoint the projected source tangent orients the cap.
    /// At a closed spline seam a fillet can connect the outside endpoint offsets.
    /// A collapsed side contributes no segment. The pieces can be fitted with <see cref="CompositeOffsetPiece.ApproximateAsSpline"/>.
    /// </remarks>
    /// <exception cref="ArgumentException">The reference normal is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance, side choice, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The offset geometry or a required trim cannot be represented.</exception>
    public CompositeOffsetPiece[] CreateOffsets(Vector3d normal, double distance, CurveOffsetSide sides = CurveOffsetSide.Both,
        bool trim = true, double tolerance = 1e-5) =>
        CompositeCurve3d.CreateSingleCurveOffsets(this, normal, distance, sides, trim, tolerance);
}

public sealed partial class CompositeCurve3d
{
    internal static CompositeOffsetPiece[] CreateSingleCurveOffsets(BSplineCurve curve, Vector3d normal, double distance,
        CurveOffsetSide sides, bool trim, double tolerance)
    {
        CompositeOffsetRequest[] requests = [new(new CompositeCurve3d([new(curve)]), sides)];
        var raw = CreateUntrimmedOffsets(requests, normal, distance, CurveOffsetCorner.Fillet, tolerance);
        var magnitude = Math.Abs(distance);
        if (sides == CurveOffsetSide.Both && magnitude > 0)
        {
            var start = curve.Evaluate(curve.DomainStart, SplineKnotSide.Right);
            var end = curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
            if (!HaveClosedOffsetEnds(start, end))
            {
                var right = (OffsetCurve3d)raw[0].Curve;
                raw = [..raw,
                    CreateOffsetCap(right, curve.DomainStart, start, SplineKnotSide.Right, CurveOffsetPieceKind.StartCap),
                    CreateOffsetCap(right, curve.DomainEnd, end, SplineKnotSide.Left, CurveOffsetPieceKind.EndCap)];
            }
        }

        var offsets = RemoveCollapsedOffsets(raw);
        return trim ? TrimOffsetPieces(requests, offsets, magnitude, tolerance) : offsets;
    }

    private static CompositeOffsetPiece CreateOffsetCap(OffsetCurve3d right, double parameter, Point3d center,
        SplineKnotSide side, CurveOffsetPieceKind kind)
    {
        var (point, derivative) = right.EvaluateWithDerivative(parameter, side);
        var radial = point.OffsetFrom(center);
        var radius = radial.Length;
        var direction = kind == CurveOffsetPieceKind.StartCap ? -1 : 1;
        if (!double.IsFinite(radius) || !radial.TryNormalizeDirection(out var radialDirection) ||
            !TryCreateFrame(derivative, out var frame) &&
            !TryCreateFrame(right.GetProjectedTraversalDirection(parameter, side), out frame))
            throw new ArithmeticException("The offset end cap has no representable radial and tangent frame.");
        var arc = new CircularArc3d(new Circle3d(frame, radius), 0, Math.PI).ToBSplineCurve();
        return new(arc, new(0, CurveOffsetSide.Both, kind, new(0, new ParameterInterval(parameter), Reversed: false)));

        bool TryCreateFrame(Vector3d tangent, out Frame3d result)
        {
            result = default;
            if (!tangent.TryNormalizeDirection(out var unit))
                return false;
            var axis = radialDirection.Cross(unit);
            return axis.Length > 8 * 2.220446049250313e-16 && axis.TryNormalizeDirection(out var capNormal) &&
                Frame3d.TryCreate(center, radialDirection, capNormal.Cross(radialDirection).Scale(direction), out result);
        }
    }
}
