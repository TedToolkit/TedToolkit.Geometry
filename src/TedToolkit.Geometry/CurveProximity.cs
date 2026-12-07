// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the overlap and two-way tube proof in SolidCore's curve/proximity.rs.

namespace TedToolkit.Geometry;

/// <summary>The result of looking for a common run of two bounded curves.</summary>
public enum CurveOverlapStatus
{
    /// <summary>No candidate run was found by the endpoint and loop search.</summary>
    Apart,
    /// <summary>Every point of either part is within the given distance of the other part.</summary>
    Proved,
    /// <summary>A candidate was found and the available bounds could not certify it.</summary>
    Unproved,
}

/// <summary>A candidate run, with ranges in the original curve parameters and as fractions of the input intervals.</summary>
/// <param name="FirstInterval">The part of the first curve.</param>
/// <param name="SecondInterval">The part of the second curve.</param>
/// <param name="FirstFractions">The first part as fractions of the first input interval.</param>
/// <param name="SecondFractions">The second part as fractions of the second input interval.</param>
/// <param name="SameDirection">Whether the parts follow each other in increasing parameter order.</param>
public readonly record struct CurveOverlapRun(ParameterInterval FirstInterval, ParameterInterval SecondInterval,
    ParameterInterval FirstFractions, ParameterInterval SecondFractions, bool SameDirection);

/// <summary>A common-run decision and, when found, its candidate parameter ranges.</summary>
public readonly record struct CurveOverlapResult(CurveOverlapStatus Status, CurveOverlapRun? Run);

/// <summary>Finds and certifies proximity between modeled portions of spatial curves.</summary>
public static partial class CurveProximity
{
    private const int MaximumDepth = 32;
    private const int MaximumPieces = 4096;

    /// <summary>Proves that every point of the source part lies within the distance of the target part or in an end ball.</summary>
    /// <param name="source">The curve whose points must be covered.</param>
    /// <param name="sourceInterval">The closed finite part of the source curve.</param>
    /// <param name="target">The curve to cover the source.</param>
    /// <param name="targetInterval">The closed finite part of the target curve.</param>
    /// <param name="distance">The finite nonnegative model-space distance from the target.</param>
    /// <param name="endBalls">Optional closed spheres that also cover points of the source.</param>
    /// <param name="cancellationToken">Cancels work between proof subdivisions.</param>
    /// <returns>True if the directed bound was proved. False leaves the proximity undecided.</returns>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval, the distance, or an end ball is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryProveWithinDistance(ICurve3d source, ParameterInterval sourceInterval,
        ICurve3d target, ParameterInterval targetInterval, double distance, ReadOnlySpan<Sphere3d> endBalls = default,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(target);
        ValidateInterval(sourceInterval, nameof(sourceInterval));
        ValidateInterval(targetInterval, nameof(targetInterval));
        if (!(distance >= 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        foreach (var ball in endBalls)
            if (!(ball.Center.IsFinite && ball.Radius >= 0 && double.IsFinite(ball.Radius)))
                throw new ArgumentOutOfRangeException(nameof(endBalls));
        cancellationToken.ThrowIfCancellationRequested();
        return ProveNear(source, sourceInterval, target, targetInterval, distance, endBalls, cancellationToken);
    }

    /// <summary>Looks for a common run using projected endpoints and certifies it with two-way geometric distance bounds.</summary>
    /// <param name="first">The first curve.</param>
    /// <param name="firstInterval">The first closed finite curve interval.</param>
    /// <param name="second">The second curve.</param>
    /// <param name="secondInterval">The second closed finite curve interval.</param>
    /// <param name="distance">The positive finite model-space tolerance.</param>
    /// <param name="cancellationToken">Cancels work between projections and proof subdivisions.</param>
    /// <returns>The decision and the two parameter ranges if a run was found.</returns>
    /// <remarks>Lines, polylines, conics, and B-splines with a connected, finite enclosure can be certified.
    /// A single point of contact supplies no run.</remarks>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or the distance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static CurveOverlapResult FindOverlap(ICurve3d first, ParameterInterval firstInterval,
        ICurve3d second, ParameterInterval secondInterval, double distance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateInterval(firstInterval, nameof(firstInterval));
        ValidateInterval(secondInterval, nameof(secondInterval));
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        cancellationToken.ThrowIfCancellationRequested();
        if (firstInterval.Length == 0 || secondInterval.Length == 0)
            return default;

        Span<RunEnd> ends = stackalloc RunEnd[4];
        var count = 0;
        foreach (var t in new[] { firstInterval.Min, firstInterval.Max })
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = first.Evaluate(t);
            if (FindFoot(second, secondInterval, point) is { } foot && foot.Distance <= distance)
                ends[count++] = new(t, foot.Parameter, point);
        }
        foreach (var s in new[] { secondInterval.Min, secondInterval.Max })
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = second.Evaluate(s);
            if (FindFoot(first, firstInterval, point) is { } foot && foot.Distance <= distance)
                ends[count++] = new(foot.Parameter, s, point);
        }
        if (count < 2)
            return default;

        var start = ends[0];
        var end = ends[0];
        foreach (var item in ends[1..count])
        {
            if (item.First < start.First)
                start = item;
            if (item.First >= end.First)
                end = item;
        }

        var firstPart = new ParameterInterval(start.First, end.First);
        var secondPart = new ParameterInterval(start.Second, end.Second);
        var sameDirection = start.Second <= end.Second;
        if (end.Point.OffsetFrom(start.Point).Length <= distance)
        {
            foreach (var item in ends[..count])
                secondPart = secondPart.Include(item.Second);
            if (FindLoopDirection(first, firstPart, second, secondPart, start.Point, distance) is not { } direction)
                return default;
            sameDirection = direction;
        }

        var run = new CurveOverlapRun(firstPart, secondPart, Fractions(firstPart, firstInterval),
            Fractions(secondPart, secondInterval), sameDirection);
        var proved = ProveNear(first, firstPart, second, secondPart, distance, [], cancellationToken) &&
            ProveNear(second, secondPart, first, firstPart, distance, [], cancellationToken);
        return new(proved ? CurveOverlapStatus.Proved : CurveOverlapStatus.Unproved, run);

        static ParameterInterval Fractions(ParameterInterval range, ParameterInterval whole) =>
            new((range.Min - whole.Min) / whole.Length, (range.Max - whole.Min) / whole.Length);
    }

    private static void ValidateInterval(ParameterInterval interval, string name)
    {
        if (!(interval.Length >= 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(name);
    }

    private static bool? FindLoopDirection(ICurve3d first, ParameterInterval firstPart, ICurve3d second,
        ParameterInterval secondPart, Point3d at, double distance)
    {
        try
        {
            var middle = first.EvaluateJet(firstPart.Evaluate(.5), SplineKnotSide.Left);
            if (middle.Position.OffsetFrom(at).Length <= distance ||
                FindFoot(second, secondPart, middle.Position) is not { } foot || foot.Distance > distance)
                return null;
            var tangent = second.EvaluateJet(foot.Parameter, SplineKnotSide.Left).FirstDerivative;
            return middle.FirstDerivative.Dot(tangent) > 0;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static (double Parameter, double Distance)? FindFoot(ICurve3d curve, ParameterInterval interval, Point3d point)
    {
        try
        {
            var magnitude = Math.Max(Math.Abs(point.X), Math.Max(Math.Abs(point.Y), Math.Abs(point.Z)));
            var zero = 1e-12 * (1 + magnitude);
            if (curve.DropPoint(point, new(DistanceTolerance: zero), interval).Solution is not { } hit)
                return null;

            // Near a closed seam the closest-point solver can return either end.
            // Retain that branch, snapping only to a geometrically nearby endpoint.
            var parameter = interval.Clamp(hit.Parameters.Min);
            var snap = parameter - interval.Min <= interval.Max - parameter ? interval.Min : interval.Max;
            var endpoint = curve.Evaluate(snap);
            var snappedDistance = endpoint.OffsetFrom(point).Length;
            return endpoint.OffsetFrom(hit.Point).Length <= zero && snappedDistance <= hit.Distance + zero
                ? (snap, snappedDistance) : (parameter, hit.Distance);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool ProveNear(ICurve3d source, ParameterInterval sourceRange, ICurve3d target,
        ParameterInterval targetRange, double distance, ReadOnlySpan<Sphere3d> endBalls, CancellationToken cancellationToken)
    {
        if (!CanEnclose(source) || !CanEnclose(target))
            return false;
        if (TryProveCircularRun(source, sourceRange, target, targetRange, distance))
        {
            cancellationToken.ThrowIfCancellationRequested();
            return true;
        }

        var cuts = new List<double> { sourceRange.Min };
        switch (source)
        {
            case BSplineCurve spline:
                AddKnots(spline.Knots);
                break;
            case HomogeneousBSplineCurve spline:
                AddKnots(spline.Knots);
                break;
            case Polyline3d polyline:
                for (var i = 1; i < polyline.Points.Length - 1; i++)
                    if (i > sourceRange.Min && i < sourceRange.Max)
                        cuts.Add(i);
                break;
        }
        cuts.Add(sourceRange.Max);

        var targetStart = target.Evaluate(targetRange.Min);
        var closed = target.Evaluate(targetRange.Max).OffsetFrom(targetStart).Length <= distance;
        if (closed && FindFoot(source, sourceRange, targetStart) is { } seam &&
            sourceRange.Min < seam.Parameter && seam.Parameter < sourceRange.Max && !cuts.Contains(seam.Parameter))
        {
            cuts.Add(seam.Parameter);
            cuts.Sort();
        }

        var pending = new Stack<(ParameterInterval Part, int Depth)>();
        for (var i = 1; i < cuts.Count; i++)
            pending.Push((new(cuts[i - 1], cuts[i]), MaximumDepth));

        var tried = 0;
        while (pending.TryPop(out var work))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (++tried > MaximumPieces || !TryReadTube(source, work.Part, out var piece))
                return false;
            if (IsInEndBall(piece, endBalls))
                continue;
            if (FindFoot(target, targetRange, piece.Start) is not { } a ||
                FindFoot(target, targetRange, piece.End) is not { } b)
                return false;

            var facing = new ParameterInterval(a.Parameter, b.Parameter);
            if (IsNear(piece, facing) || closed && (IsNear(piece, new(targetRange.Min, facing.Min)) ||
                IsNear(piece, new(facing.Max, targetRange.Max))))
                continue;

            var mid = work.Part.Evaluate(.5);
            if (work.Depth == 0 || !(work.Part.Min < mid && mid < work.Part.Max))
                return false;
            pending.Push((new(mid, work.Part.Max), work.Depth - 1));
            pending.Push((new(work.Part.Min, mid), work.Depth - 1));
        }
        return true;

        void AddKnots(ReadOnlySpan<double> knots)
        {
            foreach (var knot in knots)
                if (knot > cuts[^1] && knot < sourceRange.Max)
                    cuts.Add(knot);
        }

        bool IsNear(Tube piece, ParameterInterval facing)
        {
            if (!TryReadTube(target, facing, out var tube))
                return false;
            var separation = Math.Max(ReadChordDistance(new(piece.Start), tube.Start, tube.End),
                ReadChordDistance(new(piece.End), tube.Start, tube.End));
            return ((RoundedInterval)piece.Reach + separation + tube.Reach).High <= distance;
        }
    }

    private static bool IsInEndBall(Tube piece, ReadOnlySpan<Sphere3d> endBalls)
    {
        foreach (var ball in endBalls)
        {
            var center = new RoundedVector3d(ball.Center);
            var first = (new RoundedVector3d(piece.Start) - center).Length().High;
            var last = (new RoundedVector3d(piece.End) - center).Length().High;
            if (((RoundedInterval)piece.Reach + Math.Max(first, last)).High <= ball.Radius)
                return true;
        }
        return false;
    }

    private static bool CanEnclose(ICurve3d curve) => curve is Line3d or LineSegment3d or Polyline3d or BSplineCurve or
        HomogeneousBSplineCurve or Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d or Parabola3d or Hyperbola3d;

    private static bool TryReadTube(ICurve3d curve, ParameterInterval range, out Tube tube)
    {
        tube = default;
        try
        {
            if (!IsConnected(curve, range) || !CertifiedCurveSegments.TryReadProfile(curve, range, out var nets))
                return false;
            // The profile appends both authored endpoints to its sequence of Bézier nets.
            var first = Project(nets[range.Min == range.Max ? 0 : ^2][0]);
            var last = Project(nets[^1][0]);
            if (!first.IsFinite || !last.IsFinite)
                return false;
            var a = Center(first);
            var b = Center(last);
            // The longitudinal error at either endpoint also bounds any interval of projected
            // chord parameters that the connected curve does not reach.
            var reach = Math.Max((first - new RoundedVector3d(a)).Length().High,
                (last - new RoundedVector3d(b)).Length().High);
            foreach (var net in nets)
                foreach (var control in net)
                {
                    var cartesian = Project(control);
                    if (!cartesian.IsFinite)
                        return false;
                    reach = Math.Max(reach, ReadChordDistance(cartesian, a, b));
                }
            if (!double.IsFinite(reach))
                return false;
            tube = new(a, b, reach);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static RoundedVector3d Project(RoundedSplineControl control)
    {
        var numerator = new RoundedVector3d(control.X, control.Y, control.Z);
        return control.Weight == (RoundedInterval)1 ? numerator : numerator / control.Weight;
    }

    internal static bool IsConnected(ICurve3d curve, ParameterInterval range) => curve switch
    {
        BSplineCurve spline => IsConnected(spline.Knots, spline.Degree, spline.ControlPoints, spline.Weights, range),
        HomogeneousBSplineCurve spline => IsConnected(spline.Knots, spline.Degree, spline.ControlPoints, [], range),
        _ => true,
    };

    private static bool IsConnected<T>(ReadOnlySpan<double> knots, int degree, ReadOnlySpan<T> controls,
        ReadOnlySpan<double> weights, ParameterInterval range) where T : IEquatable<T>
    {
        // A two-way tube needs the intermediate-value property of a continuous path.
        // A full-multiplicity knot at either end can also expose the other one-sided limit.
        for (var i = degree + 1; i < controls.Length;)
        {
            var knot = knots[i];
            var end = i + 1;
            while (end < knots.Length && knots[end] == knot)
                end++;
            if (knot > range.Max)
                break;
            if (knot > knots[degree] && knot < knots[controls.Length] && knot >= range.Min && end - i > degree &&
                !(end - i == degree + 1 && controls[i - 1].Equals(controls[i]) &&
                    (weights.IsEmpty || weights[i - 1] == weights[i])))
                return false;
            i = end;
        }
        return true;
    }

    internal static double ReadChordDistance(RoundedVector3d point, Point3d start, Point3d end) =>
        ReadEnclosedChordDistance(point, new(start), new(end));

    internal static double ReadEnclosedChordDistance(RoundedVector3d point, RoundedVector3d start, RoundedVector3d end)
    {
        var a = Center(start);
        var along = Center(end).OffsetFrom(a);
        var offset = Center(point).OffsetFrom(a);
        var lengthSquared = along.LengthSquared;
        var fraction = lengthSquared > 0 ? Math.Clamp(offset.Dot(along) / lengthSquared, 0, 1) : 0;
        if (!double.IsFinite(fraction))
            fraction = 0;

        // Any chosen point on the chord gives an upper bound. The projection only chooses that point.
        var chord = end - start;
        return ((point - start) - chord * fraction).Length().High;
    }

    private static Point3d Center(RoundedVector3d point) =>
        new(Midpoint(point.X), Midpoint(point.Y), Midpoint(point.Z));

    private static double Midpoint(RoundedInterval range) =>
        range.Low == range.High ? range.Low : .5 * range.Low + .5 * range.High;

    private readonly record struct RunEnd(double First, double Second, Point3d Point);

    private readonly record struct Tube(Point3d Start, Point3d End, double Reach);
}
