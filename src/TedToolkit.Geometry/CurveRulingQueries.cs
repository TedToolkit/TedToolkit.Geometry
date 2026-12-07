// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts angle_crossing in SolidCore's eval/ruling.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The point where a curve piece reaches an angle or its angularly nearer endpoint.</summary>
/// <param name="Parameter">The curve parameter at the selected point.</param>
/// <param name="Point">The point on the curve at that parameter.</param>
/// <param name="ReachesAngle">True when the piece reaches the given angle. Otherwise the point is a nearer endpoint.</param>
public readonly record struct CurveRulingCrossing(double Parameter, Point3d Point, bool ReachesAngle);

/// <summary>Queries a curve's crossing of a meridian about a rotation axis.</summary>
public static class CurveRulingQueries
{
    /// <summary>Finds the meeting of a monotone curve piece with an angular half-plane.</summary>
    /// <param name="curve">The curve containing the piece.</param>
    /// <param name="interval">The finite piece interval. Its angle about the axis must be monotone and span less than half a turn.</param>
    /// <param name="axisFrame">The orthonormal frame of the axis. The angle increases from X toward Y around Z.</param>
    /// <param name="angleRadians">The finite angle of the half-plane in radians.</param>
    /// <returns>The crossing, the angularly nearer endpoint, or null when a required evaluation is unavailable.</returns>
    /// <remarks>The two endpoint evaluations use the sides inside the piece. Points on the axis are
    /// assigned angle zero. The caller supplies a piece that satisfies the monotonicity requirement.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or angle is invalid.</exception>
    public static CurveRulingCrossing? FindRulingCrossing(this ICurve3d curve, ParameterInterval interval,
        Frame3d axisFrame, double angleRadians)
    {
        ArgumentNullException.ThrowIfNull(curve);
        var start = interval.Min;
        var end = interval.Max;
        if (!(curve.DomainStart <= start && start <= end && end <= curve.DomainEnd && double.IsFinite(start) && double.IsFinite(end)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!double.IsFinite(angleRadians))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        if (!axisFrame.Origin.IsFinite || axisFrame.CheckAxes() != FrameAxisIssues.None)
            throw new ArgumentException("The axis requires an orthonormal frame.", nameof(axisFrame));

        var angle = Math.IEEERemainder(angleRadians, Math.Tau);
        var origin = ScaledVector3d.From(axisFrame.Origin.OffsetFrom(default));
        var xAxis = ScaledVector3d.From(axisFrame.XAxis);
        var yAxis = ScaledVector3d.From(axisFrame.YAxis);
        if (Sample(start, SplineKnotSide.Right) is not { } first ||
            Sample(end, start == end ? SplineKnotSide.Right : SplineKnotSide.Left) is not { } last)
            return null;
        if (first.Offset == 0)
            return new(start, first.Point, true);
        if (last.Offset == 0)
            return new(end, last.Point, true);

        // Opposite signs separated by at least half a turn bracket the wrap, which is on the opposite half-plane.
        if ((first.Offset < 0) == (last.Offset < 0) || Math.Abs(last.Offset - first.Offset) >= Math.PI)
            return Math.Abs(first.Offset) <= Math.Abs(last.Offset)
                ? new(start, first.Point, false)
                : new(end, last.Point, false);

        var low = start;
        var high = end;
        var lowNegative = first.Offset < 0;
        for (var i = 0; i < 200; i++)
        {
            var middle = double.Lerp(low, high, .5);
            if (!(low < middle && middle < high))
                break;
            if (Sample(middle, SplineKnotSide.Right) is not { } sample)
                return null;
            if (sample.Offset == 0)
                return new(middle, sample.Point, true);
            if ((sample.Offset < 0) == lowNegative)
                low = middle;
            else
                high = middle;
        }
        var parameter = double.Lerp(low, high, .5);
        return Sample(parameter, parameter == end ? SplineKnotSide.Left : SplineKnotSide.Right) is { } nearest
            ? new(parameter, nearest.Point, true)
            : null;

        (double Offset, Point3d Point)? Sample(double parameter, SplineKnotSide side)
        {
            Point3d point;
            try
            {
                point = curve.Evaluate(parameter, side);
            }
            catch (ArithmeticException)
            {
                return null;
            }
            if (!point.IsFinite)
                return null;
            var radial = ScaledVector3d.From(point.OffsetFrom(default)).Subtract(origin);
            var x = radial.Dot(xAxis);
            var y = radial.Dot(yAxis);
            var radius = x.Multiply(x).Add(y.Multiply(y)).SquareRoot();
            var azimuth = radius.IsZero ? 0 : Math.Atan2(y.Divide(radius).ToDouble(), x.Divide(radius).ToDouble());
            var offset = azimuth - angle;
            return (offset - Math.Round(offset / Math.Tau, MidpointRounding.AwayFromZero) * Math.Tau, point);
        }
    }
}
