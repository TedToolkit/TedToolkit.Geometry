// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the construction and arc-run queries in curve/arc.rs.

namespace TedToolkit.Geometry;

/// <summary>Certified comparisons of the circle geometry and the angular references of two arcs.</summary>
/// <param name="Circle">Whether the centers, radii, and oriented axes agree within tolerance.</param>
/// <param name="Frame">Whether the angle-zero reference directions agree within tolerance at the first arc's rim.</param>
public readonly record struct CircularArcAgreement(ToleranceVerdict Circle, ToleranceVerdict Frame);

/// <summary>Selects the interval and seam of a joined arc.</summary>
public enum CircularArcJoinMode
{
    /// <summary>Starts at the first arc's start and accumulates the ordered sweeps.</summary>
    Open,
    /// <summary>Joins a closed run with its seam at the first frame's angle zero.</summary>
    ClosedAtFrameStart,
    /// <summary>Joins a closed run with its seam in the middle of its longest arc, keeping the first within tolerance.</summary>
    ClosedAtLongestMidpoint,
}

public readonly partial record struct CircularArc3d
{
    /// <summary>Constructs a counterclockwise arc from the directions of two points projected perpendicular to the axis.</summary>
    /// <param name="center">The center of the circle and origin of the projection plane.</param>
    /// <param name="axis">The oriented axis.</param>
    /// <param name="start">The point whose projected distance sets the radius and whose direction defines angle zero.</param>
    /// <param name="end">The point whose projected direction sets the end angle.</param>
    /// <param name="arc">The arc on success.</param>
    /// <returns>False for nonfinite input, a vanishing axis, or a projection within 1e-9 of the axis.</returns>
    /// <remarks>An end direction within 1e-9 radians counterclockwise of the start produces a full turn.</remarks>
    public static bool TryCreateFromProjectedPoints(Point3d center, Vector3d axis, Point3d start, Point3d end,
        out CircularArc3d arc)
    {
        arc = default;
        if (!center.IsFinite || !start.IsFinite || !end.IsFinite || !CertifiedGeometry.TryGetUnitDirection(axis, out var normal))
            return false;
        var startOffset = start.OffsetFrom(center);
        var endOffset = end.OffsetFrom(center);
        var reference = startOffset.Subtract(normal.Scale(startOffset.Dot(normal)));
        var towards = endOffset.Subtract(normal.Scale(endOffset.Dot(normal)));
        var radius = reference.Length;
        var endLength = towards.Length;
        if (!(radius > MinimumArc && endLength > MinimumArc && double.IsFinite(endLength)) ||
            !TryCreateFromAxis(center, normal, reference, radius, 0, Math.Tau, out var full) ||
            !full.TryGetDirectionAngle(center.Along(towards, 1), out var angle))
            return false;
        arc = angle > MinimumArc ? new(full.Circle, 0, angle) : full;
        return true;
    }

    /// <summary>Gets the angle of a point about the supporting axis, in radians in [0, 2π).</summary>
    /// <returns>False for a nonfinite point or an unrepresentable projection.</returns>
    public bool TryGetDirectionAngle(Point3d point, out double angleRadians)
    {
        angleRadians = 0;
        var local = Circle.Frame.DropToPlane(point);
        if (!double.IsFinite(local.X) || !double.IsFinite(local.Y))
            return false;
        var angle = Math.Atan2(local.Y, local.X);
        var wrapped = angle >= 0 ? angle : angle + Math.Tau;
        angleRadians = wrapped < Math.Tau ? wrapped : 0;
        return true;
    }

    /// <summary>Compares the supporting circles and separately compares their angular references.</summary>
    /// <param name="other">The second arc.</param>
    /// <param name="tolerance">The finite nonnegative distance tolerance.</param>
    /// <remarks>Axis disagreement is measured at the larger rim. Reference disagreement is measured at this arc's rim.
    /// A frame outside the certified rounding allowance leaves both comparisons undecided.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public CircularArcAgreement CompareSupportingCircle(CircularArc3d other, double tolerance)
    {
        CertifiedGeometry.ValidateTolerance(tolerance);
        if (!HasCertifiedFrame() || !other.HasCertifiedFrame())
            return default;
        var first = Circle.Frame;
        var second = other.Circle.Frame;
        var firstAxis = first.XAxis.Cross(first.YAxis);
        var secondAxis = second.XAxis.Cross(second.YAxis);
        var axisError = 2 * FrameError + 4 * CertifiedGeometry.Gamma(2);
        var sameWay = CertifiedGeometry.DotUnitVectors(firstAxis, secondAxis, axisError, axisError).Above(0);
        var tilt = CertifiedGeometry.Scale(DirectionGap(firstAxis, secondAxis, axisError), Math.Max(Circle.Radius, other.Circle.Radius));
        var centers = CertifiedGeometry.Distance(first.Origin, second.Origin).AtMost(tolerance);
        var radii = CertifiedGeometry.AbsoluteDifference(Circle.Radius, other.Circle.Radius).AtMost(tolerance);
        var circle = CertifiedGeometry.And(CertifiedGeometry.And(centers, radii), CertifiedGeometry.And(sameWay, tilt.AtMost(tolerance)));
        var frame = CertifiedGeometry.Scale(DirectionGap(first.XAxis, second.XAxis, FrameError), Circle.Radius).AtMost(tolerance);
        return new(circle, frame);
    }

    /// <summary>Compares a point with a point of the supporting circle at a possibly uncertain angle.</summary>
    /// <param name="point">The comparison point.</param>
    /// <param name="angleRadians">The finite reference angle in radians.</param>
    /// <param name="angleError">The finite nonnegative absolute angular uncertainty in radians.</param>
    /// <param name="tolerance">The finite nonnegative distance tolerance.</param>
    /// <returns>The certified comparison or an undecided result when the bound cannot establish it.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public ToleranceVerdict ComparePointAtAngle(Point3d point, double angleRadians, double angleError, double tolerance)
    {
        CertifiedGeometry.ValidateTolerance(tolerance);
        if (!TryEvaluateWithErrorBound(angleRadians, angleError, out var expected, out var error))
            return ToleranceVerdict.Undecided;
        var distance = CertifiedGeometry.Distance(point, expected);
        return new BoundedScalar(distance.Value, distance.ErrorBound + error).AtMost(tolerance);
    }

    /// <summary>Joins arcs whose endpoints and accumulated angles are proved to agree on the first arc's circle.</summary>
    /// <param name="arcs">The arcs in traversal order.</param>
    /// <param name="mode">The open interval or the requested seam for a closed run.</param>
    /// <param name="tolerance">The finite nonnegative distance tolerance.</param>
    /// <param name="joined">The joined arc on success.</param>
    /// <returns>False for an empty, unproved, invalid, or unrepresentable run.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The mode or tolerance is invalid.</exception>
    public static bool TryJoin(ReadOnlySpan<CircularArc3d> arcs, CircularArcJoinMode mode, double tolerance, out CircularArc3d joined)
    {
        CertifiedGeometry.ValidateTolerance(tolerance);
        if (mode is not (CircularArcJoinMode.Open or CircularArcJoinMode.ClosedAtFrameStart or CircularArcJoinMode.ClosedAtLongestMidpoint))
            throw new ArgumentOutOfRangeException(nameof(mode));
        joined = default;
        if (arcs.IsEmpty)
            return false;

        var first = arcs[0];
        var angle = first.StartAngleRadians;
        var size = Math.Abs(angle);
        var longest = 0d;
        var seam = angle;
        for (var i = 0; i < arcs.Length; i++)
        {
            var current = arcs[i];
            var sweep = current.SweepAngle;
            if (!current.HasSweepGeometry || first.CompareSupportingCircle(current, tolerance).Circle != ToleranceVerdict.Yes)
                return false;

            var longer = new BoundedScalar(sweep - longest, CertifiedGeometry.Gamma(2) * (sweep + longest));
            if (i == 0 || CertifiedGeometry.Scale(longer, first.Circle.Radius).Above(tolerance) == ToleranceVerdict.Yes)
            {
                longest = sweep;
                seam = angle + .5 * sweep;
            }

            angle += sweep;
            size += sweep;
            var endPoint = current.Circle.Evaluate(current.EndAngleRadians);
            if (first.ComparePointAtAngle(endPoint, angle, CertifiedGeometry.Gamma(i + 2) * size, tolerance) != ToleranceVerdict.Yes)
                return false;
            if (i + 1 < arcs.Length || mode != CircularArcJoinMode.Open)
            {
                var next = arcs[(i + 1) % arcs.Length];
                var nextStart = next.Circle.Evaluate(next.StartAngleRadians);
                if (CertifiedGeometry.Distance(endPoint, nextStart).AtMost(tolerance) != ToleranceVerdict.Yes)
                    return false;
            }
        }

        var start = first.StartAngleRadians;
        var width = angle - start;
        if (mode != CircularArcJoinMode.Open)
        {
            var error = CertifiedGeometry.Gamma(arcs.Length + 1) * size + CertifiedGeometry.Gamma(2) * (Math.Abs(angle) + Math.Abs(start) + Math.Tau);
            if (new BoundedScalar(Math.Abs(width - Math.Tau), error).AtMost(Math.PI) != ToleranceVerdict.Yes)
                return false;
            start = mode == CircularArcJoinMode.ClosedAtFrameStart ? 0 : seam;
            width = Math.Tau;
            angle = start + width;
        }

        if (!(double.IsFinite(angle) && width > MinimumArc && width <= Math.Tau * (1 + 1e-12)))
            return false;
        if (angle - start > Math.Tau)
            angle = Math.BitDecrement(start + Math.Tau);
        if (angle - start <= MinimumArc)
            return false;
        joined = new(first.Circle, start, angle);
        return true;
    }

    internal double SweepAngle => EndAngleRadians - StartAngleRadians;

    internal bool HasSweepGeometry => SweepAngle > MinimumArc && Circle.Radius > MinimumArc && HasCertifiedFrame();

    private bool HasCertifiedFrame()
    {
        var frame = Circle.Frame;
        return frame.Origin.IsFinite && ProvesUnitLength(frame.XAxis) && ProvesUnitLength(frame.YAxis) &&
               ProvesPerpendicular(frame.XAxis, frame.YAxis, 0, FrameError);
    }

    private static BoundedScalar DirectionGap(Vector3d first, Vector3d second, double componentError)
    {
        var gap = second.Subtract(first).Length;
        var rounding = CertifiedGeometry.Gamma(5);
        return new(gap, (2 * componentError + 2 * CertifiedGeometry.Gamma(1)) * (1 + rounding) + rounding * gap);
    }
}
