// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent cone, crossing reach and tangent departure in SolidCore's curve/proximity.rs.

namespace TedToolkit.Geometry;

public static partial class CurveProximity
{
    private const int CrossingWindows = 8;
    private const double AngleRoundOff = 8 * 2.220446049250313e-16;

    /// <summary>Bounds how far a transverse uncertainty can move the crossing between two curves.</summary>
    /// <param name="first">The first curve.</param>
    /// <param name="firstParameter">The first curve's parameter at the crossing.</param>
    /// <param name="second">The second curve.</param>
    /// <param name="secondParameter">The second curve's parameter at the crossing.</param>
    /// <param name="point">The position of the crossing.</param>
    /// <param name="tolerance">The finite positive transverse uncertainty in model units.</param>
    /// <param name="cancellationToken">Cancels work between parameter windows and Bézier nets.</param>
    /// <returns>The enclosed reach, or null when a transverse crossing cannot be certified.</returns>
    /// <remarks>The caller supplies the crossing and its parameters. Their local tangent cones bound
    /// the minimum crossing angle across a window wide enough to cover the returned reach.</remarks>
    public static double? GetCrossingReach(ICurve3d first, double firstParameter, ICurve3d second,
        double secondParameter, Point3d point, double tolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        cancellationToken.ThrowIfCancellationRequested();
        if (!point.IsFinite || !(tolerance > 0 && double.IsFinite(tolerance)) ||
            ReadStationSpeed(first, firstParameter) is not { } firstSpeed ||
            ReadStationSpeed(second, secondParameter) is not { } secondSpeed)
            return null;

        var width = 4 * tolerance;
        for (var i = 0; i < CrossingWindows && double.IsFinite(width); i++, width *= 4)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = ReadWindow(first, firstParameter, width / firstSpeed);
            var b = ReadWindow(second, secondParameter, width / secondSpeed);
            if (ReadTangentCone(first, a, cancellationToken) is not { } firstCone ||
                ReadTangentCone(second, b, cancellationToken) is not { } secondCone)
                return null;

            var left = new RoundedVector3d(firstCone.Axis);
            var right = new RoundedVector3d(secondCone.Axis);
            var angle = Math.Atan2(left.Cross(right).Length().Low, left.Dot(right).Magnitude) - AngleRoundOff;
            var separation = ((RoundedInterval)angle - firstCone.HalfAngle - secondCone.HalfAngle).Low;
            if (!(separation > 0))
                continue;
            var sine = Math.BitDecrement(Math.Sin(separation));
            var reach = ((RoundedInterval)tolerance / sine).High;
            if (double.IsFinite(reach) && reach <= CoveredDistance(first, a, point, firstCone) &&
                reach <= CoveredDistance(second, b, point, secondCone))
                return reach;
        }
        return null;
    }

    /// <summary>Bounds how far a curve can depart from a line near a known parameter of the curve.</summary>
    /// <param name="curve">The curve to enclose.</param>
    /// <param name="parameter">The parameter near the line's origin.</param>
    /// <param name="line">The reference line through the vicinity of the supplied parameter.</param>
    /// <param name="reach">The finite positive radius around the line's origin.</param>
    /// <param name="cancellationToken">Cancels work between parameter windows and Bézier nets.</param>
    /// <returns>The upper bound on the local departure, or null when it cannot be certified.</returns>
    /// <remarks>The bound covers the local branch through the supplied parameter up to the reach in both directions.</remarks>
    public static double? GetTangentDeparture(ICurve3d curve, double parameter, Line3d line, double reach,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        cancellationToken.ThrowIfCancellationRequested();
        if (!line.Origin.IsFinite || !line.Direction.TryNormalizeDirection(out var axis) ||
            !(reach > 0 && double.IsFinite(reach)) || ReadStationSpeed(curve, parameter) is not { } speed)
            return null;

        var lower = ReadSide(forward: false);
        var upper = ReadSide(forward: true);
        return lower is { } a && upper is { } b ? Math.Max(a, b) : null;

        double? ReadSide(bool forward)
        {
            var boundary = forward ? curve.DomainEnd : curve.DomainStart;
            if (parameter == boundary)
                return 0;
            var width = 1.25 * reach;
            for (var i = 0; i < CrossingWindows && double.IsFinite(width); i++, width *= 4)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var step = width / speed;
                var limit = forward ? Math.Min(parameter + step, boundary) : Math.Max(parameter - step, boundary);
                if (limit == parameter)
                    continue;
                var range = new ParameterInterval(parameter, limit);
                if (ReadTangentCone(curve, range, cancellationToken) is not { } cone)
                    return null;

                var far = forward ? cone.End : cone.Start;
                if (limit != boundary && CoveredDistance(far, line.Origin, cone.HalfAngle) < reach)
                    continue;

                var direction = new RoundedVector3d(cone.Axis);
                var reference = new RoundedVector3d(axis);
                var dot = direction.Dot(reference);
                var minAbsDot = dot.Low >= 0 ? dot.Low : Math.Max(0, -dot.High);
                var angle = Math.Atan2(direction.Cross(reference).Length().High, minAbsDot);
                var spread = ((RoundedInterval)angle + cone.HalfAngle + AngleRoundOff).High;
                if (!(spread < Math.PI / 2))
                    return null;
                var near = forward ? cone.Start : cone.End;
                var offset = (near - new RoundedVector3d(line.Origin)).Length();
                var departure = (offset + (reach + offset) * Math.BitIncrement(Math.Sin(spread))).High;
                return double.IsFinite(departure) ? departure : null;
            }
            return null;
        }
    }

    private static ParameterInterval ReadWindow(ICurve3d curve, double at, double halfWidth) =>
        new(Math.Max(at - halfWidth, curve.DomainStart), Math.Min(at + halfWidth, curve.DomainEnd));

    private static double CoveredDistance(ICurve3d curve, ParameterInterval range, Point3d point, TangentCone cone) =>
        Math.Min(range.Min == curve.DomainStart ? double.PositiveInfinity : CoveredDistance(cone.Start, point, cone.HalfAngle),
            range.Max == curve.DomainEnd ? double.PositiveInfinity : CoveredDistance(cone.End, point, cone.HalfAngle));

    private static double CoveredDistance(RoundedVector3d end, Point3d point, double halfAngle)
    {
        var distance = (end - new RoundedVector3d(point)).Length();
        var cosine = Math.BitDecrement(Math.Cos(halfAngle));
        return (distance * cosine).Low;
    }

    private static double? ReadStationSpeed(ICurve3d curve, double parameter)
    {
        if (!double.IsFinite(parameter) || parameter < curve.DomainStart || parameter > curve.DomainEnd)
            return null;
        try
        {
            var speed = curve.EvaluateJet(parameter, SplineKnotSide.Right).FirstDerivative.Length;
            return speed > 0 && double.IsFinite(speed) ? speed : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    internal static bool HasOpenBoundaryTangentCone(BSplineCurve curve, ParameterInterval range, CancellationToken cancellationToken) =>
        ReadTangentCone(curve, range, cancellationToken) is not null ||
        ReadTangentCone(curve, range, cancellationToken, subdivisionDepth: 2) is not null;

    internal static bool TryReadCommonBoundaryAxis(BSplineCurve first, ParameterInterval firstSpan, BSplineCurve second,
        ParameterInterval secondSpan, CancellationToken cancellationToken, out Vector3d axis)
    {
        axis = default;
        if (ReadTangentCone(first, firstSpan, cancellationToken) is not { } a ||
            ReadTangentCone(second, secondSpan, cancellationToken) is not { } b)
            return false;
        var reference = new RoundedVector3d(a.Axis);
        var facing = new RoundedVector3d(b.Axis);
        var dot = reference.Dot(facing);
        var alignment = Math.Max(dot.Low, -dot.High);
        if (!(alignment > 0))
            return false;
        var angle = Math.Atan2(reference.Cross(facing).ScaledLength().High, alignment) + AngleRoundOff;
        if (!(((RoundedInterval)angle + b.HalfAngle).High < Math.PI / 2))
            return false;
        axis = a.Axis;
        return true;
    }

    private static TangentCone? ReadTangentCone(ICurve3d curve, ParameterInterval range, CancellationToken cancellationToken,
        int subdivisionDepth = 0)
    {
        if (!CanEnclose(curve) || !(range.Length > 0 && double.IsFinite(range.Length)))
            return null;
        try
        {
            if (!IsConnected(curve, range) ||
                !CertifiedCurveSegments.TryRead(curve, range, reversed: false, subdivisionDepth, out var nets))
                return null;
            var start = Project(nets[0][0]);
            var end = Project(nets[^1][^1]);
            if (!start.IsFinite || !end.IsFinite || !Center(end).OffsetFrom(Center(start)).TryNormalizeDirection(out var axis))
                return null;
            var direction = new RoundedVector3d(axis);

            var halfAngle = 0d;
            foreach (var net in nets)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var points = Array.ConvertAll(net, Project);
                if (Array.Exists(points, point => !point.IsFinite))
                    return null;
                // Positive rational weights express the derivative as a nonnegative
                // combination of the ordered differences of Cartesian Bézier controls.
                for (var i = 0; i < points.Length; i++)
                    for (var j = i + 1; j < points.Length; j++)
                    {
                        var difference = points[j] - points[i];
                        var dot = direction.Dot(difference).Low;
                        if (!(dot > 0))
                            return null;
                        var cross = direction.Cross(difference).Length().High;
                        var angle = Math.Atan2(cross, dot) + AngleRoundOff;
                        if (!(angle < Math.PI / 2))
                            return null;
                        halfAngle = Math.Max(halfAngle, Math.BitIncrement(angle));
                    }
            }
            return new(axis, halfAngle, start, end);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private readonly record struct TangentCone(Vector3d Axis, double HalfAngle, RoundedVector3d Start, RoundedVector3d End);
}
