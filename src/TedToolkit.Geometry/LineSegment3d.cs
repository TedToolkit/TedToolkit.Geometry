// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmLine::CreateLineSegment and the segment distance routines in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Classifies a point relative to the oriented supporting line of a segment in XY.</summary>
public enum LineSide
{
    /// <summary>The distance to the supporting line is below the native zero threshold.</summary>
    OnLine,
    /// <summary>The point is on the left or the native XY orientation is indeterminate.</summary>
    Left,
    /// <summary>The point is on the right.</summary>
    Right,
}

/// <summary>A bounded spatial segment parameterized from zero at its start to one at its end.</summary>
/// <param name="Start">The start point.</param>
/// <param name="End">The end point.</param>
public readonly partial record struct LineSegment3d(Point3d Start, Point3d End) : ICurve3d
{
    private Line3d Line => new(Start, End.OffsetFrom(Start));

    /// <summary>Creates a bounded line with the supplied endpoints on [0, 1].</summary>
    /// <param name="start">The finite start position.</param>
    /// <param name="end">The finite end position, at a representable distance of at least 1e-12 from the start.</param>
    /// <param name="segment">The segment on success, otherwise the default value.</param>
    public static bool TryCreate(Point3d start, Point3d end, out LineSegment3d segment)
    {
        segment = default;
        if (!start.IsFinite || !end.IsFinite)
            return false;
        var length = end.OffsetFrom(start).Length;
        if (!double.IsFinite(length) || length < Line3d.EffectiveZero)
            return false;
        segment = new(start, end);
        return true;
    }

    /// <summary>Interpolates between the endpoints, extrapolating for parameters outside zero to one.</summary>
    public Point3d Evaluate(double parameter) => parameter switch
    {
        0 => Start,
        1 => End,
        _ => Start.Along(End.OffsetFrom(Start), parameter),
    };

    /// <summary>Represents this segment as a clamped degree-one spline on [0, 1].</summary>
    /// <exception cref="ArgumentException">An endpoint is nonfinite.</exception>
    public BSplineCurve ToBSplineCurve() => new(1, [Start, End], [0, 0, 1, 1]);

    /// <summary>Represents the supporting line over a finite interval as a clamped degree-one spline.</summary>
    /// <param name="interval">The increasing interval in the original line parameter, where zero and one denote the segment endpoints.</param>
    /// <exception cref="ArgumentOutOfRangeException">The interval lacks a finite positive width.</exception>
    /// <exception cref="ArithmeticException">An evaluated endpoint exceeds the finite range.</exception>
    public BSplineCurve ToBSplineCurve(ParameterInterval interval)
    {
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var start = Evaluate(interval.Min);
        var end = Evaluate(interval.Max);
        if (!start.IsFinite || !end.IsFinite)
            throw new ArithmeticException("A line spline endpoint exceeds the finite range.");
        return new(1, [start, end], [interval.Min, interval.Min, interval.Max, interval.Max]);
    }

    internal static bool CanJoinAlongChord(Point3d start, Point3d end, Point3d join, Point3d otherJoin, double tolerance)
    {
        var chord = end.OffsetFrom(start);
        return chord.TryNormalizeDirection(out var unit) && WithinTolerance(DistanceToChord(join)) && WithinTolerance(DistanceToChord(otherJoin));

        bool WithinTolerance(double distance) => tolerance == 0 ? distance == 0 : distance < tolerance;

        double DistanceToChord(Point3d point)
        {
            var offset = point.OffsetFrom(start);
            var along = offset.Dot(unit);
            if (along <= 0)
                return offset.Length;
            if (along >= chord.Dot(unit))
                return point.OffsetFrom(end).Length;
            return offset.Cross(unit).Length;
        }
    }

    double ICurve3d.DomainStart => 0;

    double ICurve3d.DomainEnd => 1;

    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side) =>
        new(Evaluate(parameter), End.OffsetFrom(Start), default, default(Vector3d));

    /// <summary>Returns the closest point and distance, clamping the parameter to the endpoints.</summary>
    public (double Parameter, Point3d Point, double Distance) ClosestPointTo(Point3d point)
    {
        var line = Line;
        var parameter = Math.Clamp(line.ClosestParameterTo(point), 0, 1);
        var closest = line.Evaluate(parameter);
        return (parameter, closest, Math.Sqrt(closest.OffsetFrom(point).LengthSquared));
    }

    /// <summary>Tests whether the point is within tolerance of the segment and reports the closest parameter and distance.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or non-finite.</exception>
    public bool Contains(Point3d point, double tolerance, out double parameter, out double distance)
    {
        ValidateTolerance(tolerance);
        (parameter, _, distance) = ClosestPointTo(point);
        return distance <= tolerance;
    }

    /// <summary>Returns the angular departure from perpendicular in radians at the closest segment point.</summary>
    public double AngleFromPerpendicular(Point3d point, out double parameter)
    {
        var line = Line;
        var projected = line.ClosestParameterTo(point);
        parameter = Math.Clamp(projected, 0, 1);
        if (projected == parameter)
            return 0;

        var offset = point.OffsetFrom(line.Evaluate(parameter));
        if (offset.LengthSquared < Line3d.SquaredZero)
            return 0;

        return Math.Abs(offset.AngleTo(line.Direction) - Math.PI / 2);
    }

    /// <summary>Classifies the XY orientation using the displacement from the closest point on the supporting line.</summary>
    public LineSide GetSideInXY(Point3d point)
    {
        var line = Line;
        var gap = point.OffsetFrom(line.Evaluate(line.ClosestParameterTo(point)));
        if (gap.LengthSquared < Line3d.EffectiveZero)
            return LineSide.OnLine;

        var direction = line.Direction;
        if (direction.X * direction.X + direction.Y * direction.Y < 100 * Line3d.SquaredZero ||
            gap.X * gap.X + gap.Y * gap.Y < 100 * Line3d.SquaredZero)
            return LineSide.Left;

        return direction.X * gap.Y - direction.Y * gap.X < 0 ? LineSide.Right : LineSide.Left;
    }

    /// <summary>Writes up to two closest parameter pairs in the native candidate order, including ties within tolerance.</summary>
    /// <returns>The number of pairs written. Each pair includes the distance between its points.</returns>
    /// <exception cref="ArgumentException">The destination has fewer than two entries.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or non-finite.</exception>
    public int GetClosestPairs(LineSegment3d other,
        Span<(double FirstParameter, double SecondParameter, double Distance)> destination, double tolerance = 0)
    {
        if (destination.Length < 2)
            throw new ArgumentException("The destination must hold two parameter pairs.", nameof(destination));
        ValidateTolerance(tolerance);

        var firstLine = Line;
        var secondLine = other.Line;
        if (firstLine.Direction.LengthSquared < Line3d.SquaredZero)
        {
            var nearest = other.ClosestPointTo(Start);
            destination[0] = (0, nearest.Parameter, nearest.Distance);
            return 1;
        }
        if (secondLine.Direction.LengthSquared < Line3d.SquaredZero)
        {
            var nearest = ClosestPointTo(other.Start);
            destination[0] = (nearest.Parameter, 0, nearest.Distance);
            return 1;
        }

        var count = 0;
        var toOtherStart = ClosestPointTo(other.Start);
        AddClosestPair(destination, ref count, (toOtherStart.Parameter, 0, toOtherStart.Distance), tolerance);
        var toOtherEnd = ClosestPointTo(other.End);
        AddClosestPair(destination, ref count, (toOtherEnd.Parameter, 1, toOtherEnd.Distance), tolerance);
        var toStart = other.ClosestPointTo(Start);
        AddClosestPair(destination, ref count, (0, toStart.Parameter, toStart.Distance), tolerance);
        var toEnd = other.ClosestPointTo(End);
        AddClosestPair(destination, ref count, (1, toEnd.Parameter, toEnd.Distance), tolerance);

        if (firstLine.TryGetClosestParameters(secondLine, out var parameters))
        {
            var first = Math.Clamp(parameters.FirstParameter, 0, 1);
            var second = Math.Clamp(parameters.SecondParameter, 0, 1);
            var distance = Math.Sqrt(firstLine.Evaluate(first).OffsetFrom(secondLine.Evaluate(second)).LengthSquared);
            AddClosestPair(destination, ref count, (first, second, distance), tolerance);
        }

        return count;
    }

    private static void AddClosestPair(Span<(double FirstParameter, double SecondParameter, double Distance)> candidates,
        ref int count, (double FirstParameter, double SecondParameter, double Distance) candidate, double tolerance)
    {
        if (count == 0 || candidate.Distance < candidates[0].Distance - tolerance)
        {
            candidates[0] = candidate;
            count = 1;
            return;
        }

        var lastDistance = candidates[count - 1].Distance;
        if (candidate.Distance > lastDistance + tolerance)
            return;
        if (candidate.Distance >= lastDistance)
        {
            if (count == 1)
                candidates[count++] = candidate;
            return;
        }

        if (candidate.Distance > candidates[0].Distance)
            candidates[1] = candidate;
        else
        {
            candidates[1] = candidates[0];
            candidates[0] = candidate;
        }
        count = 2;
    }

    private static void ValidateTolerance(double tolerance)
    {
        if (tolerance < 0 || !double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }
}
