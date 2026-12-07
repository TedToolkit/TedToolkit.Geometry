// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/teeth/outline.rs.

using System.Collections.Immutable;
using static TedToolkit.Geometry.ToothCurveBounds;
using static TedToolkit.Geometry.ToothCurveSampling;

namespace TedToolkit.Geometry;

/// <summary>Why a tooth outline or its sampling cannot be constructed.</summary>
public enum ToothOutlineRefusal
{
    /// <summary>The geometry contains an invalid or out-of-range coordinate or angle.</summary>
    NonfiniteGeometry,
    /// <summary>Successive pieces fail to meet.</summary>
    OpenJoin,
    /// <summary>The requested accuracy of an individual chord cannot be proved.</summary>
    ChordUnproved,
    /// <summary>One curve would require too many points.</summary>
    CurveTooFine,
    /// <summary>Repeating the tooth would require too many points.</summary>
    OutlineTooFine,
    /// <summary>The closed outline has fewer than three points.</summary>
    TooCoarse,
    /// <summary>The outline does not enclose a positive counterclockwise area.</summary>
    NotCounterClockwise,
    /// <summary>The closed outline passes through itself.</summary>
    CrossesItself,
    /// <summary>The crossing test could not finish within its geometry work bound.</summary>
    CrossingCheckTooIntricate,
    /// <summary>The requested tooth angle is nonfinite.</summary>
    NonfiniteToothAngle,
    /// <summary>No tooth top could be located near the requested angle.</summary>
    MissingToothTop,
    /// <summary>The selected tops meet without an intervening tooth space.</summary>
    TopsMeet,
}

/// <summary>The geometry or certificate that prevented construction of a tooth outline.</summary>
public sealed class ToothOutlineException : InvalidOperationException
{
    internal ToothOutlineException(ToothOutlineRefusal reason, double requestedTolerance = double.NaN, double reachedBound = double.PositiveInfinity)
        : base($"The tooth outline could not be constructed ({reason}).")
    {
        Reason = reason;
        RequestedTolerance = requestedTolerance;
        ReachedBound = double.IsNaN(reachedBound) ? double.PositiveInfinity : reachedBound;
    }

    /// <summary>The reason construction failed.</summary>
    public ToothOutlineRefusal Reason { get; }
    /// <summary>The tolerance being proved, or NaN for a geometric refusal.</summary>
    public double RequestedTolerance { get; }
    /// <summary>The error bound reached, or positive infinity when no finite bound was established.</summary>
    public double ReachedBound { get; }
}

/// <summary>A checked counterclockwise outline made by repeating a chain about the origin.</summary>
public sealed partial class ToothOutline
{
    internal const double MaximumLength = 100_000;
    internal const int MaximumTeeth = 2_000;
    private const int MaximumOutlinePoints = 8_000_000;

    private ToothOutline(int toothCount, ImmutableArray<ToothOutlinePiece> pieces, double tolerance,
        ImmutableArray<Point2d> samples, double minimumRadius, double maximumRadius)
    {
        ToothCount = toothCount;
        ToothPieces = pieces;
        Tolerance = tolerance;
        ToothPoints = samples;
        MinimumRadius = minimumRadius;
        MaximumRadius = maximumRadius;
    }

    /// <summary>The number of times the tooth pattern repeats around the origin.</summary>
    public int ToothCount { get; }
    /// <summary>The directed pieces of one tooth.</summary>
    public ImmutableArray<ToothOutlinePiece> ToothPieces { get; }
    /// <summary>The requested chord tolerance in model units.</summary>
    public double Tolerance { get; }
    /// <summary>The angle to the next tooth in radians.</summary>
    public double PitchAngle => Math.Tau / ToothCount;
    /// <summary>The sample points for one tooth, with its closing endpoint supplied by the following tooth.</summary>
    public ImmutableArray<Point2d> ToothPoints { get; }
    /// <summary>The smallest radius measured from the origin, using the samples for any freeform piece.</summary>
    public double MinimumRadius { get; }
    /// <summary>The greatest radius measured from the origin, using the samples for any freeform piece.</summary>
    public double MaximumRadius { get; }

    /// <summary>Builds and checks a repeated outline from the counterclockwise pieces of one tooth.</summary>
    /// <param name="toothCount">The repeat count from 1 to 2,000. A single tooth represents a nonrepeating outline.</param>
    /// <param name="pieces">The directed pieces of a single tooth, with the last ending at the next tooth's first point.</param>
    /// <param name="tolerance">The positive chord tolerance in model units.</param>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or tooth count is outside the supported range.</exception>
    /// <exception cref="ToothOutlineException">A join, chord certificate, resolution, orientation, or crossing check fails.</exception>
    public static ToothOutline Create(int toothCount, ReadOnlySpan<ToothOutlinePiece> pieces, double tolerance)
    {
        ValidateTolerance(tolerance);
        ValidateRepeatCount(toothCount);
        var (chain, size, minimum, maximum) = SampleTooth(pieces, toothCount, tolerance, validate: true);
        if (pieces.IsEmpty)
            throw new ToothOutlineException(ToothOutlineRefusal.OpenJoin);
        var pitch = Math.Tau / toothCount;
        var join = JoinTolerance(size);
        for (var i = 0; i < pieces.Length; i++)
        {
            var next = i + 1 < pieces.Length ? pieces[i + 1].Start : Rotate(pieces[0].Start, pitch);
            if (Distance(pieces[i].End, next) > join)
                throw new ToothOutlineException(ToothOutlineRefusal.OpenJoin);
        }
        if ((long)chain.Length * toothCount < 3)
            throw new ToothOutlineException(ToothOutlineRefusal.TooCoarse);
        var ring = new ToothOutlineRing(chain, toothCount);
        if (!(ring.GetDoubledArea() > 0))
            throw new ToothOutlineException(ToothOutlineRefusal.NotCounterClockwise);
        if (ring.CrossesItself(JoinTolerance(Math.Max(size, maximum))))
            throw new ToothOutlineException(ToothOutlineRefusal.CrossesItself);
        return new(toothCount, [.. pieces], tolerance, chain, minimum, maximum);
    }

    /// <summary>Gets the complete closed chain, without repeating the initial point.</summary>
    /// <param name="rotationRadians">An optional rotation about the origin.</param>
    public ImmutableArray<Point2d> GetPoints(double rotationRadians = 0) => Expand(ToothPoints, ToothCount, rotationRadians);

    /// <summary>Turns the entire outline about its axis by an angle in radians, preserving its tooth count and tolerance.</summary>
    public ToothOutline Rotate(double angleRadians)
    {
        if (!double.IsFinite(angleRadians))
            throw new MasterSplineException(MasterSplineRefusal.NonfiniteAngle);
        return Create(ToothCount, [.. ToothPieces.Select(piece => piece.Rotate(angleRadians))], Tolerance);
    }

    /// <summary>Samples and repeats the pieces of a tooth supplied as previously checked data.</summary>
    /// <remarks>For authoring and checking a new outline, use <see cref="Create"/>.</remarks>
    public static ImmutableArray<Point2d> SamplePoints(int toothCount, ReadOnlySpan<ToothOutlinePiece> pieces, double tolerance,
        double rotationRadians = 0)
    {
        ValidateTolerance(tolerance);
        ValidateRepeatCount(toothCount);
        var (chain, _, _, _) = SampleTooth(pieces, toothCount, tolerance, validate: false);
        return Expand(chain, toothCount, rotationRadians);
    }

    internal static void ValidateTolerance(double tolerance)
    {
        if (!(tolerance > 0 && tolerance <= MaximumLength))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    internal static double GetCurveTolerance(double tolerance) => (Exact(tolerance) * (63d / 64d)).Low;

    internal static Point2d Rotate(Point2d point, double angle)
    {
        var (sine, cosine) = Math.SinCos(angle);
        return Rotate(point, sine, cosine);
    }

    internal static Point2d Rotate(Point2d point, double sine, double cosine) =>
        new(point.X * cosine - point.Y * sine, point.X * sine + point.Y * cosine);

    private static void ValidateRepeatCount(int toothCount)
    {
        if (toothCount is < 1 or > MaximumTeeth)
            throw new ArgumentOutOfRangeException(nameof(toothCount));
    }

    private static double JoinTolerance(double size) => 1e-9 * (1 + size);

    private static (ImmutableArray<Point2d> Chain, double Size, double MinimumRadius, double MaximumRadius) SampleTooth(
        ReadOnlySpan<ToothOutlinePiece> pieces, int toothCount, double tolerance, bool validate)
    {
        var points = ImmutableArray.CreateBuilder<Point2d>();
        if (pieces.IsEmpty)
            return (points.ToImmutable(), 0, double.PositiveInfinity, 0);

        var ends = new (Point2d Start, Point2d End, bool Present)[pieces.Length];
        var size = 0d;
        for (var i = 0; i < ends.Length; i++)
        {
            var piece = pieces[i] ?? throw new ArgumentException("Tooth pieces cannot contain null.", nameof(pieces));
            if (piece is ToothOutlinePiece.Polyline { Points.IsDefaultOrEmpty: true } && !validate)
                continue;
            var start = piece.Start;
            var end = piece.End;
            ends[i] = (start, end, true);
            size = Math.Max(size, Math.Max(MaximumCoordinate(start), MaximumCoordinate(end)));
        }

        var minimum = double.PositiveInfinity;
        var maximum = 0d;
        var join = JoinTolerance(size);
        var wrap = Rotate(ends[0].Start, Math.Tau / toothCount);
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            var current = ends[i];
            var next = ends[(i + 1) % ends.Length];
            if (validate)
                ValidatePiece(piece, current.Start, current.End);
            var gap = current.Present && next.Present ? GetDistanceUpperBound(current.End, i + 1 < pieces.Length ? next.Start : wrap) : 0;
            if (!(gap <= 2 * join))
                gap = 0;
            var within = GetRemainingTolerance(tolerance, gap, piece is ToothOutlinePiece.Polyline);
            var first = points.Count;
            AppendSamples(points, piece, within);
            if ((long)points.Count * toothCount > MaximumOutlinePoints)
                throw new ToothOutlineException(ToothOutlineRefusal.OutlineTooFine);
            if (validate)
            {
                var (low, high) = GetPieceRadii(piece, current.Start, current.End, points, first);
                minimum = Math.Min(minimum, low);
                maximum = Math.Max(maximum, high);
            }
        }
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ToothOutlineException(ToothOutlineRefusal.NonfiniteGeometry);
        return (points.ToImmutable(), size, minimum, maximum);
    }

    private static double GetRemainingTolerance(double tolerance, double gap, bool sampledCurve)
    {
        if (gap == 0)
            return tolerance;
        var available = (Exact(tolerance) - Exact(gap)).Low;
        if (!(gap > 0 && available > 0))
            throw new ToothOutlineException(ToothOutlineRefusal.ChordUnproved, tolerance, gap);
        if (sampledCurve)
        {
            var used = (Exact(GetCurveTolerance(tolerance)) + Exact(gap)).High;
            if (!(used <= tolerance))
                throw new ToothOutlineException(ToothOutlineRefusal.ChordUnproved, tolerance, used);
        }
        return available;
    }

    internal static void AppendSamples(ImmutableArray<Point2d>.Builder points, ToothOutlinePiece piece, double tolerance)
    {
        switch (piece)
        {
            case ToothOutlinePiece.Arc arc:
                AppendArc(points, arc, tolerance);
                break;
            case ToothOutlinePiece.Line line:
                points.Add(line.From);
                break;
            case ToothOutlinePiece.Polyline { Points.IsDefaultOrEmpty: false } line:
                points.AddRange(line.Points.AsSpan()[..^1]);
                break;
            case ToothOutlinePiece.Spline spline:
                AppendSpline(points, spline.Curve, tolerance);
                break;
        }
    }

    private static void AppendSpline(ImmutableArray<Point2d>.Builder points, ToothSplineCurve spline, double tolerance)
    {
        var breaks = spline.GetBreakParameters();
        var first = points.Count;
        for (var i = 1; i < breaks.Length; i++)
        {
            var from = breaks[i - 1];
            var to = breaks[i];
            var span = spline.FindSpan(from);
            var error = Math.Max(spline.GetSpanEvaluationError(span), spline.GetSpanEvaluationError(spline.FindSpan(to)));
            var sample = Sample(spline.Evaluate, (_, _) => error, (lo, hi) => spline.GetStretchDerivativeBounds(span, lo, hi), from, to, tolerance);
            points.AddRange(sample.AsSpan()[..^1]);
            if (points.Count - first > MaximumCurvePoints)
                throw new ToothOutlineException(ToothOutlineRefusal.CurveTooFine);
        }
    }

    private static void ValidatePiece(ToothOutlinePiece piece, Point2d start, Point2d end)
    {
        if (!(start.IsFinite && end.IsFinite && MaximumCoordinate(start) <= MaximumLength && MaximumCoordinate(end) <= MaximumLength))
            throw new ToothOutlineException(ToothOutlineRefusal.NonfiniteGeometry);
        if (piece is ToothOutlinePiece.Arc arc && !(arc.Center.IsFinite && arc.Radius >= 0 && double.IsFinite(arc.Radius) &&
            double.IsFinite(arc.StartAngle) && Math.Abs(arc.Sweep) <= Math.Tau))
            throw new ToothOutlineException(ToothOutlineRefusal.NonfiniteGeometry);
        if (piece is ToothOutlinePiece.Polyline line)
        {
            if (line.Points.Length is < 2 or > MaximumCurvePoints)
                throw new ToothOutlineException(ToothOutlineRefusal.NonfiniteGeometry);
            foreach (var point in line.Points)
                if (!point.IsFinite)
                    throw new ToothOutlineException(ToothOutlineRefusal.NonfiniteGeometry);
        }
    }

    private static (double Low, double High) GetPieceRadii(ToothOutlinePiece piece, Point2d start, Point2d end,
        ImmutableArray<Point2d>.Builder points, int first)
    {
        var a = Distance(default, start);
        var b = Distance(default, end);
        var low = Math.Min(a, b);
        var high = Math.Max(a, b);
        switch (piece)
        {
            case ToothOutlinePiece.Arc arc:
                var distance = Distance(default, arc.Center);
                var angle = Math.Atan2(arc.Center.Y, arc.Center.X);
                if (distance > 0 && ContainsAngle(arc, angle))
                    high = Math.Max(high, distance + arc.Radius);
                if (distance > 0 && ContainsAngle(arc, angle + Math.PI))
                    low = Math.Min(low, Math.Abs(distance - arc.Radius));
                break;
            case ToothOutlinePiece.Line:
                low = DistanceToChord(default, start, end);
                break;
            default:
                for (var i = first; i < points.Count; i++)
                {
                    var radius = Distance(default, points[i]);
                    low = Math.Min(low, radius);
                    high = Math.Max(high, radius);
                }
                break;
        }
        return (low, high);
    }

    private static bool ContainsAngle(ToothOutlinePiece.Arc arc, double angle)
    {
        var sweepSign = double.IsNegative(arc.Sweep) ? -1 : 1;
        return PositiveModulo((angle - arc.StartAngle) * sweepSign, Math.Tau) <= Math.Abs(arc.Sweep);
    }

    internal static double PositiveModulo(double value, double modulus)
    {
        var remainder = value % modulus;
        return remainder < 0 ? remainder + modulus : remainder;
    }

    private static double MaximumCoordinate(Point2d point) => Math.Max(
        double.IsFinite(point.X) ? Math.Abs(point.X) : 0, double.IsFinite(point.Y) ? Math.Abs(point.Y) : 0);

    private static ImmutableArray<Point2d> Expand(ImmutableArray<Point2d> tooth, int toothCount, double rotation)
    {
        if (!double.IsFinite(rotation))
            throw new ToothOutlineException(ToothOutlineRefusal.NonfiniteGeometry);
        var points = ImmutableArray.CreateBuilder<Point2d>(tooth.Length * toothCount);
        var pitch = Math.Tau / toothCount;
        for (var i = 0; i < toothCount; i++)
        {
            var (sine, cosine) = Math.SinCos(rotation + pitch * i);
            foreach (var point in tooth)
                points.Add(Rotate(point, sine, cosine));
        }
        return points.MoveToImmutable();
    }
}
