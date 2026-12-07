// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts closest_point and closest_point_over in solidcore-ops/src/curve.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Finds the nearest point on the native range of a free curve record.</summary>
    /// <param name="curve">A segment, circle, ellipse, polyline, or spatial spline record.</param>
    /// <param name="point">The target, with finite components of magnitude at most 1e9.</param>
    /// <param name="tolerance">The finite positive model-space search tolerance.</param>
    /// <returns>The nearest curve point and its distance, or <see langword="null"/> if no point is found.</returns>
    /// <remarks>
    /// The range is [0, 1] for a segment, [0, 2π] in radians for a circle or ellipse, the vertex index
    /// range for a polyline, and the active knot range for a spline.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The target or curve record is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve has no supported free spatial form.</exception>
    /// <exception cref="ArithmeticException">The query exceeds the available precision.</exception>
    public static CurvePointRecord? FindClosestPoint(CurveRecord curve, Coordinate3 point, double tolerance = 1e-8) =>
        FindClosestPointCore(curve, point, null, tolerance);

    /// <summary>Finds the nearest point on a specified interval of a free curve record.</summary>
    /// <param name="curve">A segment, circle, ellipse, polyline, or spatial spline record.</param>
    /// <param name="interval">The increasing search interval, with finite endpoints of magnitude at most 1e12.</param>
    /// <param name="point">The target, with finite components of magnitude at most 1e9.</param>
    /// <param name="tolerance">The finite positive model-space search tolerance.</param>
    /// <returns>The nearest curve point and its distance, or <see langword="null"/> if no point is found.</returns>
    /// <remarks>
    /// An explicit segment interval can extend beyond [0, 1]. Its parameters still use the displacement
    /// from the segment's start to its end. A conic interval can start on any turn and span at most one
    /// turn within parameter roundoff. A conic bound sufficiently close to a quarter turn uses that
    /// angle. Polyline and spline intervals must lie inside their native ranges. A closest interior
    /// point retains its parameter even when it lies within the search tolerance of an interval end.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The target or curve record is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve has no supported free spatial form.</exception>
    /// <exception cref="ArithmeticException">The query exceeds the available precision.</exception>
    public static CurvePointRecord? FindClosestPointOver(CurveRecord curve, TrimIntervalRecord interval, Coordinate3 point,
        double tolerance = 1e-8) => FindClosestPointCore(curve, point, interval, tolerance);

    private static CurvePointRecord? FindClosestPointCore(CurveRecord curve, Coordinate3 point, TrimIntervalRecord? interval,
        double tolerance)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!FitsRayCoordinate(point, 1e9))
            throw new ArgumentException("The target exceeds the supported finite coordinate range.", nameof(point));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        CheckRayQueryCurve(curve);

        ParameterInterval? range = null;
        if (interval is { } requested)
        {
            if (!(requested.Start < requested.End && Math.Abs(requested.Start) <= MaximumRayCurveCoefficient &&
                Math.Abs(requested.End) <= MaximumRayCurveCoefficient))
                throw new ArgumentOutOfRangeException(nameof(interval));
            range = new(requested.Start, requested.End);
        }

        var geometry = CurveConverter.ToKernel(curve);
        var authoredTurnOffset = 0d;
        var hasConicRange = range.HasValue && geometry is (Circle3d or Ellipse3d);
        if (range is { } authored)
        {
            if (geometry is LineSegment3d segment)
                geometry = new Line3d(segment.Start, segment.End.OffsetFrom(segment.Start));
            else if (hasConicRange)
                (range, authoredTurnOffset) = ReadClosestPointConicRange(authored);
        }

        if (geometry.DropPoint(Read(point), new(DistanceTolerance: tolerance), range).Solution is not { } result)
            return null;

        var parameter = result.Parameters.Min;
        if (hasConicRange)
        {
            // The analytic solution already uses geometric angles. Choose the principal
            // angle's turn nearest the shifted solution in the original record chart.
            var angle = Math.IEEERemainder(parameter, Math.Tau);
            var near = parameter + authoredTurnOffset;
            parameter = angle + Math.Tau * Math.Round((near - angle) / Math.Tau, MidpointRounding.AwayFromZero);
        }
        return new(parameter, Write(result.Point), result.Distance);
    }

    private static (ParameterInterval Range, double AuthoredTurnOffset) ReadClosestPointConicRange(ParameterInterval interval)
    {
        if (!PlanarConic.IsSingleTurn(interval))
            throw new ArgumentOutOfRangeException(nameof(interval));

        var shift = interval.Max > Math.Tau ? -Math.Tau * Math.Ceiling((interval.Max - Math.Tau) / Math.Tau)
            : interval.Min < -Math.Tau ? Math.Tau * Math.Ceiling((-Math.Tau - interval.Min) / Math.Tau) : 0;
        var movedStart = interval.Min + shift;
        var start = SnapQuarter(movedStart);
        var end = SnapQuarter(interval.Max + shift);
        if (!(start < end))
            throw new ArgumentOutOfRangeException(nameof(interval));
        return (new(start, end), interval.Min - movedStart);

        static double SnapQuarter(double angle)
        {
            const double toleranceDegrees = 1e-9;
            var degrees = double.RadiansToDegrees(angle);
            var quarter = Math.Round(degrees / 90);
            return Math.Abs(quarter) <= 4 && Math.Abs(degrees - 90 * quarter) <= toleranceDegrees
                ? quarter * (Math.PI / 2)
                : angle;
        }
    }
}
