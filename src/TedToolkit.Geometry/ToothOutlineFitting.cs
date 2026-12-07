// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fit, joined directions and one_piece in solidcore/src/teeth/fit.rs.

using System.Collections.Immutable;
using static TedToolkit.Geometry.ToothCurveSampling;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>The check that prevented fitting a sampled tooth curve.</summary>
public enum ToothFitRefusal
{
    /// <summary>The source chords are too coarse for the requested tolerance.</summary>
    SourceTooCoarse,
    /// <summary>The requested tolerance is too fine for the scale of the source geometry.</summary>
    ToleranceTooFine,
    /// <summary>The source has too few distinct points or too many points.</summary>
    CurvePointCount,
    /// <summary>The source chord chain has zero or nonfinite length.</summary>
    CurveHasNoLength,
    /// <summary>The points cannot determine all free control coordinates.</summary>
    FitNotSolvable,
    /// <summary>The fitted coordinates are not finite.</summary>
    NonfiniteFit,
    /// <summary>Certifying the fit exceeded the allowed work or precision.</summary>
    DistanceUnproved,
    /// <summary>The fitted curve is outside the allowed deviation.</summary>
    SplineNotWithin,
    /// <summary>The fit would require more than 200 control points.</summary>
    TooManyControlPoints,
    /// <summary>The run contains no pieces.</summary>
    EmptyRun,
    /// <summary>Two successive pieces fail the run's join check.</summary>
    OpenRun,
    /// <summary>The run includes nonfinite geometry.</summary>
    NonfiniteRun,
    /// <summary>The sampled run exceeds the supported point count.</summary>
    RunTooLong,
    /// <summary>No Bézier of the supported degrees can fit the joined run.</summary>
    RunNotOnePiece,
}

/// <summary>A failed fit of a sampled tooth curve or a joined run of tooth pieces.</summary>
public sealed class ToothFitException : InvalidOperationException
{
    internal ToothFitException(ToothFitRefusal reason, double reachedBound = double.PositiveInfinity, Exception? inner = null)
        : base($"The tooth curve could not be fitted ({reason}).", inner) => (Reason, ReachedBound) = (reason, reachedBound);

    /// <summary>The check that failed.</summary>
    public ToothFitRefusal Reason { get; }

    /// <summary>The last upper distance bound when one was available.</summary>
    public double ReachedBound { get; }
}

/// <summary>An outline made of exact curve pieces and fitted splines, with a bound for each fitted piece.</summary>
/// <param name="Outline">The fitted outline.</param>
/// <param name="DeviationBounds">The bounds in source piece order. An unchanged piece has a null bound.</param>
/// <param name="SourceTolerance">The chord tolerance of the original outline.</param>
public sealed record FittedToothOutline(ToothOutline Outline, ImmutableArray<double?> DeviationBounds, double SourceTolerance);

/// <summary>A single Bézier that approximates a connected run of tooth pieces.</summary>
/// <param name="Piece">The Bézier spline, with the original run's endpoint positions and the first piece's role.</param>
/// <param name="DeviationBound">The proved model-space distance bound from the source run.</param>
public sealed record FittedToothBezier(ToothOutlinePiece.Spline Piece, double DeviationBound);

/// <summary>Fits sampled tooth curves for use in exact profiles and sweeps.</summary>
public static partial class ToothOutlineFitting
{
    internal const double SourceShare = .025;
    private const double SmoothJoin = .02;

    /// <summary>Fits the sampled pieces of a tooth outline with polynomial splines, preserving the authored exact pieces.</summary>
    /// <param name="outline">The checked tooth outline.</param>
    /// <param name="tolerance">The maximum deviation from the source geometry in model units.</param>
    /// <param name="degree">The fitted spline degree from two through nine.</param>
    public static FittedToothOutline FitSplines(this ToothOutline outline, double tolerance, int degree = 3)
    {
        ArgumentNullException.ThrowIfNull(outline);
        ToothOutline.ValidateTolerance(tolerance);
        if (degree is < 2 or > ToothSplineCurve.MaximumDegree)
            throw new ArgumentOutOfRangeException(nameof(degree));
        var tooth = outline.ToothPieces;
        var sampled = tooth.Any(piece => piece is ToothOutlinePiece.Polyline);
        var source = sampled ? outline.Tolerance : 0;
        if (!(source <= tolerance * SourceShare))
            throw new ToothFitException(ToothFitRefusal.SourceTooCoarse);
        var size = EndSize(tooth.AsSpan());
        if (!(double.IsFinite(size) && tolerance >= 1e-10 * (1 + size)))
            throw new ToothFitException(ToothFitRefusal.ToleranceTooFine);
        var allowance = ((Interval)tolerance - source).Low;
        var joins = GetJoinDirections(tooth, outline.PitchAngle);
        var same = 1e-12 * (1 + size);
        var fitted = ImmutableArray.CreateBuilder<ToothOutlinePiece>(tooth.Length);
        var bounds = ImmutableArray.CreateBuilder<double?>(tooth.Length);
        var fits = new CurveFit?[tooth.Length];
        for (var i = 0; i < tooth.Length; i++)
        {
            if (tooth[i] is not ToothOutlinePiece.Polyline polyline)
            {
                fitted.Add(tooth[i]);
                bounds.Add(null);
                continue;
            }

            var directions = Directions(i);
            var points = Clean(polyline.Points.AsSpan());
            var original = FindMirror(i, polyline);
            CurveFit fit;
            if (original >= 0 && fits[original] is { } earlier && earlier.Starts.Length == points.Length)
            {
                var mirrored = ReflectSpline(earlier.Curve);
                var starts = earlier.Starts.Reverse().Select(u => 1 - u).ToArray();
                var bound = Certify(mirrored, points, starts, allowance, out _);
                fit = new(mirrored, starts, bound);
            }
            else
            {
                var symmetric = IsSymmetric(polyline.Points.AsSpan(), 2 * source + 1e-9 * (1 + size));
                fit = FitCurve(points, allowance, degree, directions, symmetric);
            }
            if (!(fit.Bound <= allowance))
                throw new ToothFitException(ToothFitRefusal.SplineNotWithin, fit.Bound);
            fits[i] = fit;
            fitted.Add(new ToothOutlinePiece.Spline(fit.Curve.Planar, polyline.Role));
            bounds.Add(Math.Min(tolerance, ((Interval)fit.Bound + source).High));
        }
        return new(ToothOutline.Create(outline.ToothCount, fitted.ToArray(), tolerance), bounds.MoveToImmutable(), outline.Tolerance);

        (Vector2d? Start, Vector2d? End) Directions(int index) =>
            (index == 0 ? joins[^1]?.Rotate(-outline.PitchAngle) : joins[index - 1], joins[index]);

        int FindMirror(int index, ToothOutlinePiece.Polyline polyline)
        {
            for (var j = 0; j < index; j++)
            {
                if (tooth[j] is not ToothOutlinePiece.Polyline other || !AreMirrors(polyline.Points.AsSpan(), other.Points.AsSpan(), same))
                    continue;
                var (start, end) = Directions(j);
                var (ownStart, ownEnd) = Directions(index);
                return SameDirection(ownStart, Reflect(end)) && SameDirection(ownEnd, Reflect(start)) ? j : -1;
            }
            return -1;
        }
    }

    /// <summary>Fits a connected run as a single Bézier of the lowest acceptable degree from three through nine.</summary>
    /// <param name="run">The pieces ordered continuously from the start to the end of the run.</param>
    /// <param name="tolerance">The maximum model-space deviation from the input run.</param>
    public static FittedToothBezier FitBezierRun(ReadOnlySpan<ToothOutlinePiece> run, double tolerance)
    {
        ToothOutline.ValidateTolerance(tolerance);
        if (run.IsEmpty)
            throw new ToothFitException(ToothFitRefusal.EmptyRun);
        var size = EndSize(run);
        if (!double.IsFinite(size))
            throw new ToothFitException(ToothFitRefusal.NonfiniteRun);
        var source = tolerance * SourceShare;
        var allowance = ((Interval)tolerance - source).Low;
        var join = 1e-9 * (1 + size);
        var samples = ImmutableArray.CreateBuilder<Point2d>();
        foreach (var piece in run)
        {
            var last = samples.Count == 0 ? (Point2d?)null : samples[^1];
            if (last.HasValue && Distance(last.Value, piece.Start) > join)
                throw new ToothFitException(ToothFitRefusal.OpenRun);
            var separation = last is { } previous ? ToothCurveBounds.GetDistanceUpperBound(previous, piece.Start) : 0;
            var room = ((Interval)source - separation).Low;
            if (!(room > 0))
                throw new ToothFitException(ToothFitRefusal.OpenRun, separation);

            var start = samples.Count;
            if (piece is ToothOutlinePiece.Line line)
                for (var i = 0; i <= ToothSplineCurve.MaximumDegree; i++)
                    samples.Add(line.Start.Along(line.End.OffsetFrom(line.Start), i / (double)(ToothSplineCurve.MaximumDegree + 1)));
            else
                ToothOutline.AppendSamples(samples, piece, room);
            if (last.HasValue && start < samples.Count)
                samples.RemoveAt(start);
            samples.Add(piece.End);
            if (samples.Count > MaximumCurvePoints)
                throw new ToothFitException(ToothFitRefusal.RunTooLong);
        }
        var points = Clean(samples.ToArray());
        if (points.Any(p => !p.IsFinite))
            throw new ToothFitException(ToothFitRefusal.NonfiniteRun);
        var (data, _) = GetData(points);
        var directions = (GetSide(run[0], false)?.Direction, GetSide(run[^1], true)?.Direction);
        for (var degree = 3; degree <= ToothSplineCurve.MaximumDegree; degree++)
        {
            var knots = InitialKnots(degree, 0);
            var working = data.ToList();
            if (!Interlaced(degree, knots, working))
                continue;
            var solved = Solve(degree, knots, working, points[0], points[^1], directions);
            solved = Correct(degree, knots, data, ref working, solved, points[0], points[^1], directions);
            if (!(solved.StartDistance > 0 && solved.EndDistance > 0))
                continue;
            var curve = new FitCurveData(degree, knots, solved.Controls);
            var bound = Certify(curve, points, working.Select(d => d.Parameter).ToArray(), allowance, out _);
            if (bound <= allowance)
                return new(new(curve.Planar, run[0].Role), Math.Min(tolerance, ((Interval)bound + source).High));
        }
        throw new ToothFitException(ToothFitRefusal.RunNotOnePiece);
    }

    private static double EndSize(ReadOnlySpan<ToothOutlinePiece> pieces)
    {
        var size = 0d;
        foreach (var piece in pieces)
        {
            var (start, end) = (piece.Start, piece.End);
            size = Math.Max(size, Math.Max(Math.Max(Math.Abs(start.X), Math.Abs(start.Y)), Math.Max(Math.Abs(end.X), Math.Abs(end.Y))));
        }
        return size;
    }

    private readonly record struct Side(Vector2d Direction, bool Exact, Point2d At, Point2d? Next = null);

    private static Side? GetSide(ToothOutlinePiece piece, bool atEnd)
    {
        switch (piece)
        {
            case ToothOutlinePiece.Arc arc when arc.Radius > 0 && arc.Sweep != 0:
                var (sine, cosine) = Math.SinCos(atEnd ? arc.StartAngle + arc.Sweep : arc.StartAngle);
                var sign = Math.Sign(arc.Sweep);
                return new(new(-sine * sign, cosine * sign), true, atEnd ? arc.End : arc.Start);
            case ToothOutlinePiece.Line line when Unit(line.To.OffsetFrom(line.From)) is { } unit:
                return new(unit, true, atEnd ? line.To : line.From);
            case ToothOutlinePiece.Spline spline:
                var controls = spline.Curve.ControlPoints;
                var first = atEnd ? controls[^1] : controls[0];
                for (var i = 1; i < controls.Length; i++)
                {
                    var next = atEnd ? controls[^(i + 1)] : controls[i];
                    if (Unit(next.OffsetFrom(first)) is { } away)
                        return new(atEnd ? -away : away, true, first);
                }
                return null;
            case ToothOutlinePiece.Polyline polyline when polyline.Points.Length >= 2:
                var p0 = atEnd ? polyline.Points[^1] : polyline.Points[0];
                var p1 = atEnd ? polyline.Points[^2] : polyline.Points[1];
                Point2d? p2 = polyline.Points.Length < 3 ? null : atEnd ? polyline.Points[^3] : polyline.Points[2];
                return Leaving(p0, p1, p2) is { } d ? new(atEnd ? -d : d, false, p0, p1) : null;
            default:
                return null;
        }
    }

    private static Vector2d? Leaving(Point2d p0, Point2d p1, Point2d? third)
    {
        var first = p1.OffsetFrom(p0);
        if (third is not { } p2)
            return Unit(first);
        var h1 = Distance(p0, p1);
        var h2 = Distance(p1, p2);
        if (!(h1 > 0 && h2 > 0))
            return Unit(first);
        var b = (h1 + h2) / (h1 * h2);
        var c = -h1 / (h2 * (h1 + h2));
        return Unit(first * b + p2.OffsetFrom(p0) * c);
    }

    private static Vector2d?[] GetJoinDirections(ImmutableArray<ToothOutlinePiece> tooth, double pitch)
    {
        var directions = new Vector2d?[tooth.Length];
        for (var i = 0; i < tooth.Length; i++)
        {
            if (GetSide(tooth[i], true) is not { } before || GetSide(tooth[(i + 1) % tooth.Length], false) is not { } after)
                continue;
            if (i + 1 == tooth.Length)
                after = after with { Direction = after.Direction.Rotate(pitch), At = ToothOutline.Rotate(after.At, pitch),
                    Next = after.Next is { } n ? ToothOutline.Rotate(n, pitch) : null };
            if (!(AngleBetween(before.Direction, after.Direction) < SmoothJoin))
                continue;
            var direction = before.Exact || !after.Exact ? before.Direction : after.Direction;
            if (!before.Exact && !after.Exact && before.Next is { } p && after.Next is { } q)
            {
                var h0 = Distance(p, before.At);
                var h1 = Distance(before.At, q);
                if (h0 > 0 && h1 > 0)
                    direction = Unit(before.At.OffsetFrom(p) * (h1 / (h0 + h1) / h0) + q.OffsetFrom(before.At) * (h0 / (h0 + h1) / h1)) ?? direction;
            }
            directions[i] = direction;
        }
        return directions;
    }

    private static Point2d Mirror(Point2d point) => new(point.X, -point.Y);

    private static Vector2d? Reflect(Vector2d? direction) => direction is { } d ? new(-d.X, d.Y) : null;

    private static bool SameDirection(Vector2d? a, Vector2d? b) => a is { } left && b is { } right
        ? left.Dot(right) > 0 && AngleBetween(left, right) < 1e-9 : !a.HasValue && !b.HasValue;

    private static double AngleBetween(Vector2d a, Vector2d b) => Math.Abs(Math.Atan2(a.Cross(b), a.Dot(b)));

    private static Vector2d? Unit(Vector2d vector)
    {
        var length = double.Hypot(vector.X, vector.Y);
        return length > 0 && double.IsFinite(length) ? new(vector.X / length, vector.Y / length) : null;
    }

    private static bool AreMirrors(ReadOnlySpan<Point2d> a, ReadOnlySpan<Point2d> b, double tolerance)
    {
        if (a.Length != b.Length)
            return false;
        for (var i = 0; i < a.Length; i++)
            if (!(Distance(a[i], Mirror(b[^(i + 1)])) <= tolerance))
                return false;
        return true;
    }

    private static bool IsSymmetric(ReadOnlySpan<Point2d> points, double tolerance)
    {
        if (points.Length < 3 || Distance(Mirror(points[0]), points[^1]) > tolerance)
            return false;
        var first = 0;
        for (var i = points.Length - 1; i >= 0; i--)
        {
            var target = Mirror(points[i]);
            var (best, bestIndex) = (double.PositiveInfinity, first);
            for (var j = first; j < Math.Min(first + 8, points.Length - 1); j++)
            {
                var distance = DistanceToChord(target, points[j], points[j + 1]);
                if (distance < best)
                    (best, bestIndex) = (distance, j);
            }
            if (!(best <= tolerance))
                return false;
            first = bestIndex;
        }
        return true;
    }

    private static FitCurveData ReflectSpline(FitCurveData curve) => new(curve.Degree,
        curve.Knots.Reverse().Select(k => 1 - k).ToArray(), curve.Planar.ControlPoints.ToArray().Reverse().Select(Mirror).ToArray());
}
