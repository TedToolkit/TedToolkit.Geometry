// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts spatial line routines in SmGeomUtility.cpp and SmApiCreateLine, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>An infinite spatial line parameterized as an origin plus a scaled direction.</summary>
/// <param name="Origin">The point at parameter zero.</param>
/// <param name="Direction">The displacement per unit of parameter.</param>
public readonly partial record struct Line3d(Point3d Origin, Vector3d Direction) : ICurve3d
{
    internal const double EffectiveZero = 1e-12;
    internal const double SquaredZero = 1e-24;

    /// <summary>Creates a regular unbounded line while preserving the supplied parameter speed.</summary>
    /// <param name="origin">A finite point at parameter zero.</param>
    /// <param name="direction">A direction at least 1e-12 long, with components in the native range of ±1e18.</param>
    /// <param name="line">The line on success, otherwise the default value.</param>
    public static bool TryCreate(Point3d origin, Vector3d direction, out Line3d line)
    {
        line = default;
        if (!origin.IsFinite || !(direction.MaximumMagnitude <= 1e18 && direction.LengthSquared >= SquaredZero))
            return false;
        line = new(origin, direction);
        return true;
    }

    /// <summary>Evaluates the line at a natural parameter.</summary>
    public Point3d Evaluate(double parameter) => Origin.Along(Direction, parameter);

    /// <summary>Extends a bounded interval along this line to join a second, contiguous line interval.</summary>
    /// <param name="other">The other line, with its own parameter orientation and speed.</param>
    /// <param name="interval">This line's finite interval of positive width.</param>
    /// <param name="otherInterval">The other line's finite interval of positive width.</param>
    /// <param name="end">The endpoint to extend in this line's parameterization.</param>
    /// <param name="otherEnd">The endpoint to join in the other line's parameterization.</param>
    /// <param name="gapTolerance">The optional absolute tolerance. The default is 0.001 times the combined interval lengths.</param>
    /// <returns>The joined interval in this line's parameterization, or null when the line pieces cannot form a straight join.</returns>
    /// <exception cref="ArgumentException">A line has invalid geometry.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval, endpoint, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">An endpoint or the joined parameter exceeds the available precision.</exception>
    public ParameterInterval? JoinWith(Line3d other, ParameterInterval interval, ParameterInterval otherInterval,
        CurveEnd end, CurveEnd otherEnd, double? gapTolerance = null)
    {
        BSplineCurve.ValidateJoinEnd(end, nameof(end));
        BSplineCurve.ValidateJoinEnd(otherEnd, nameof(otherEnd));
        BSplineCurve.ValidateJoinTolerance(gapTolerance);
        if (!Origin.IsFinite || !other.Origin.IsFinite || !Direction.TryNormalizeDirection(out _) ||
            !other.Direction.TryNormalizeDirection(out _))
            throw new ArgumentException("The lines require finite origins and nonzero directions.", nameof(other));
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!(otherInterval.Length > 0 && double.IsFinite(otherInterval.Length)))
            throw new ArgumentOutOfRangeException(nameof(otherInterval));

        var start = Evaluate(interval.Min);
        var finish = Evaluate(interval.Max);
        var otherStart = other.Evaluate(otherInterval.Min);
        var otherFinish = other.Evaluate(otherInterval.Max);
        if (!start.IsFinite || !finish.IsFinite || !otherStart.IsFinite || !otherFinish.IsFinite)
            throw new ArithmeticException("The line endpoints exceed the finite coordinate range.");
        var shared = end == CurveEnd.End ? finish : start;
        var otherShared = otherEnd == CurveEnd.End ? otherFinish : otherStart;
        var far = otherEnd == CurveEnd.End ? otherStart : otherFinish;
        var tolerance = gapTolerance ?? (.001 * finish.OffsetFrom(start).Length + .001 * otherFinish.OffsetFrom(otherStart).Length);
        if (shared.OffsetFrom(otherShared).Length > tolerance)
            return null;
        var fixedEnd = end == CurveEnd.End ? start : finish;
        if (!LineSegment3d.CanJoinAlongChord(fixedEnd, far, shared, otherShared, tolerance))
            return null;

        var magnitude = Direction.MaximumMagnitude;
        var scaled = Direction.Divide(magnitude);
        var parameter = far.OffsetFrom(Origin).Divide(magnitude).Dot(scaled) / scaled.LengthSquared;
        if (!double.IsFinite(parameter))
            throw new ArithmeticException("The joined line parameter exceeds the finite range.");
        if (end == CurveEnd.End ? parameter < interval.Max : parameter > interval.Min)
            return null;
        var joined = end == CurveEnd.End ? new ParameterInterval(interval.Min, parameter) : new(parameter, interval.Max);
        if (!double.IsFinite(joined.Length))
            throw new ArithmeticException("The joined parameter interval exceeds the finite range.");
        return joined;
    }

    double ICurve3d.DomainStart => double.NegativeInfinity;

    double ICurve3d.DomainEnd => double.PositiveInfinity;

    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side) =>
        new(Evaluate(parameter), Direction, default, default(Vector3d));

    /// <summary>Projects a point to the line's parameter. A negligible direction uses parameter zero.</summary>
    public double ClosestParameterTo(Point3d point)
    {
        var squared = Direction.LengthSquared;
        return squared < SquaredZero ? 0 : point.OffsetFrom(Origin).Dot(Direction) / squared;
    }

    /// <summary>Returns the point projection, its natural parameter, and its distance from the input.</summary>
    public (double Parameter, Point3d Point, double Distance) ClosestPointTo(Point3d point)
    {
        var parameter = ClosestParameterTo(point);
        var closest = Evaluate(parameter);
        return (parameter, closest, Math.Sqrt(closest.OffsetFrom(point).LengthSquared));
    }

    /// <summary>Projects a point onto a finite interval on this line and clips the foot to its endpoints.</summary>
    /// <param name="point">The finite point to project.</param>
    /// <param name="interval">The closed interval in natural line parameters. A single parameter is allowed.</param>
    /// <returns>The clipped parameter, line point, and Euclidean distance.</returns>
    /// <exception cref="ArgumentException">The point or the line contains a nonfinite component.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval is unordered or has a nonfinite endpoint.</exception>
    /// <exception cref="ArithmeticException">The line point or distance exceeds the finite range.</exception>
    public (double Parameter, Point3d Point, double Distance) ClosestPointTo(Point3d point, ParameterInterval interval)
    {
        ValidateBoundedProjection(point, interval);
        // Line::drop_point_fast clips the natural parameter before measuring the gap.
        var parameter = Math.Clamp(GetFiniteProjectionParameter(point), interval.Min, interval.Max);
        var closest = EvaluateProjection(parameter);
        var distance = closest.OffsetFrom(point).Length;
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The clipped line projection exceeds the finite coordinate range.");
        return (parameter, closest, distance);
    }

    /// <summary>Recovers the perpendicular foot and checks whether the point belongs to the bounded line.</summary>
    /// <param name="point">The finite point to invert.</param>
    /// <param name="interval">The closed interval in natural line parameters.</param>
    /// <returns>The unclipped parameter and whether it lies in the interval with a gap within the coordinate-scaled zero.</returns>
    /// <exception cref="ArgumentException">The point or the line contains a nonfinite component.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval is unordered or has a nonfinite endpoint.</exception>
    /// <exception cref="ArithmeticException">The unbounded projection parameter exceeds the finite range.</exception>
    public (double Parameter, bool IsOnCurve) InvertPoint(Point3d point, ParameterInterval interval)
    {
        ValidateBoundedProjection(point, interval);
        var parameter = GetFiniteProjectionParameter(point);
        if (!double.IsFinite(parameter))
            throw new ArithmeticException("The line inversion parameter exceeds the finite range.");
        if (parameter < interval.Min || parameter > interval.Max)
            return (parameter, false);

        // SolidCore's STEP inversion scales the zero at the projected position.
        var foot = EvaluateProjection(parameter);
        return (parameter, foot.IsFinite && foot.OffsetFrom(point).Length <= EffectiveZero * (1 + foot.MaximumMagnitude));
    }

    private Point3d EvaluateProjection(double parameter) =>
        new(Math.FusedMultiplyAdd(parameter, Direction.X, Origin.X),
            Math.FusedMultiplyAdd(parameter, Direction.Y, Origin.Y), Math.FusedMultiplyAdd(parameter, Direction.Z, Origin.Z));

    private void ValidateBoundedProjection(Point3d point, ParameterInterval interval)
    {
        if (!(interval.Min <= interval.Max && double.IsFinite(interval.Min) && double.IsFinite(interval.Max)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!point.IsFinite || !Origin.IsFinite || !Direction.IsFinite)
            throw new ArgumentException("Projection requires a finite point, origin, and direction.");
    }

    internal double GetFiniteProjectionParameter(Point3d point)
    {
        var squared = Direction.LengthSquared;
        if (squared < SquaredZero)
            return 0;
        var projection = point.OffsetFrom(Origin).Dot(Direction);
        if (double.IsFinite(squared) && double.IsFinite(projection))
            return projection / squared;

        var direction = ScaledVector3d.From(Direction);
        var offset = ScaledVector3d.From(point.OffsetFrom(default)).Subtract(ScaledVector3d.From(Origin.OffsetFrom(default)));
        return offset.Dot(direction).Divide(direction.Dot(direction)).ToDouble();
    }

    /// <summary>Finds the parameters of the common perpendicular between two lines.</summary>
    /// <returns>False when either direction is negligible or there is no unique common perpendicular.</returns>
    public bool TryGetClosestParameters(Line3d other, out (double FirstParameter, double SecondParameter) parameters)
    {
        parameters = default;
        if (!HasDirection(Direction) || !HasDirection(other.Direction) ||
            !Direction.Cross(other.Direction).TryUnitize(out var normal) ||
            !normal.Cross(Direction).TryUnitize(out var firstNormal) ||
            !normal.Cross(other.Direction).TryUnitize(out var secondNormal))
            return false;

        if (!TryIntersectPlane(other.Origin, secondNormal, out var first) ||
            !other.TryIntersectPlane(Origin, firstNormal, out var second))
            return false;

        parameters = (first, second);
        return true;
    }

    /// <summary>Finds the natural line parameter at a plane crossing.</summary>
    /// <returns>False for degenerate inputs, parallelism within tolerance, or a non-finite parameter.</returns>
    public bool TryIntersectPlane(Point3d planeOrigin, Vector3d normal, out double parameter)
    {
        parameter = 0;
        if (!TryPlaneDenominator(normal, out var denominator))
            return false;

        var offset = -normal.Dot(planeOrigin.OffsetFrom(default));
        var crossing = -(offset + Origin.OffsetFrom(default).Dot(normal)) / denominator;
        if (!double.IsFinite(crossing))
            return false;
        parameter = crossing;
        return true;
    }

    /// <summary>Finds the line parameter and the coordinates of a crossing in a plane's U and V basis.</summary>
    /// <returns>False when the axes are degenerate, the line is parallel to the plane, or a coordinate is non-finite.</returns>
    public bool TryIntersectPlane(Point3d planeOrigin, Vector3d uAxis, Vector3d vAxis,
        out double parameter, out Point2d coordinates)
    {
        parameter = 0;
        coordinates = default;
        var normal = uAxis.Cross(vAxis);
        if (!HasDirection(uAxis) || !HasDirection(vAxis) || !TryPlaneDenominator(normal, out var denominator))
            return false;

        var offset = Origin.OffsetFrom(planeOrigin);
        var crossing = -normal.Dot(offset) / denominator;
        var u = offset.Cross(vAxis).Dot(Direction) / denominator;
        var v = uAxis.Cross(offset).Dot(Direction) / denominator;
        if (!double.IsFinite(crossing) || !double.IsFinite(u) || !double.IsFinite(v))
            return false;
        parameter = crossing;
        coordinates = new(u, v);
        return true;
    }

    /// <summary>Writes the four parameter pairs returned by the equal-angle line distance construction.</summary>
    /// <remarks>The pinned construction can return repeated pairs. Its result order is preserved.</remarks>
    /// <returns>Whether the lines admit a unique common perpendicular and the requested distance reaches it.</returns>
    /// <exception cref="ArgumentException">The destination has fewer than four entries.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance is negative or non-finite.</exception>
    public bool TryGetParametersAtDistance(Line3d other, double distance,
        Span<(double FirstParameter, double SecondParameter)> destination)
    {
        if (destination.Length < 4)
            throw new ArgumentException("The destination must hold four parameter pairs.", nameof(destination));
        if (distance < 0 || !double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!TryGetClosestParameters(other, out var closest))
            return false;

        var separation = Math.Sqrt(Evaluate(closest.FirstParameter).OffsetFrom(other.Evaluate(closest.SecondParameter)).LengthSquared);
        if (separation > distance)
            return false;

        var halfAngle = Direction.AngleTo(other.Direction) * 0.5;
        var halfChord = Math.Sqrt(distance * distance - separation * separation) / 2;
        var alongFirst = halfChord / Math.Sin(halfAngle);
        var alongSecond = halfChord / Math.Sin(Math.PI - halfAngle);
        var scaleFirst = 1 / Math.Sqrt(Direction.LengthSquared);
        var scaleSecond = 1 / Math.Sqrt(other.Direction.LengthSquared);
        if (!double.IsFinite(alongFirst) || !double.IsFinite(alongSecond))
            return false;

        destination[0] = (closest.FirstParameter + alongFirst * scaleFirst, closest.SecondParameter + alongFirst * scaleSecond);
        destination[1] = (closest.FirstParameter - alongFirst * scaleFirst, closest.SecondParameter - alongFirst * scaleSecond);
        destination[2] = (closest.FirstParameter + alongSecond * scaleFirst, closest.SecondParameter + alongSecond * scaleSecond);
        destination[3] = (closest.FirstParameter - alongSecond * scaleFirst, closest.SecondParameter - alongSecond * scaleSecond);
        return true;
    }

    private bool TryPlaneDenominator(Vector3d normal, out double denominator)
    {
        denominator = Direction.Dot(normal);
        var tolerance = EffectiveZero * Direction.MaximumMagnitude + SquaredZero;
        return HasDirection(Direction) && HasDirection(normal) && double.IsFinite(denominator) &&
            Math.Abs(denominator) >= tolerance;
    }

    private static bool HasDirection(Vector3d direction) =>
        double.IsFinite(direction.LengthSquared) && direction.LengthSquared >= SquaredZero;
}
