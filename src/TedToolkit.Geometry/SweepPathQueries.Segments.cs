// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts Segment, segments_join, path_as_segments and closed_loop in curve/path.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A point rotated around an axis to describe a circular path segment.</summary>
/// <param name="Start">The start point of the segment.</param>
/// <param name="Center">A point on the rotation axis.</param>
/// <param name="Axis">A nonzero oriented axis.</param>
/// <param name="AngleRadians">The positive right-handed rotation angle in radians.</param>
public readonly record struct SweepPathRotation(Point3d Start, Point3d Center, Vector3d Axis, double AngleRadians)
{
    internal bool TryReadGeometry(out Vector3d axis, out Vector3d offset, out double radius)
    {
        axis = default;
        offset = default;
        radius = 0;
        if (!Start.IsFinite || !Center.IsFinite || !double.IsFinite(AngleRadians) ||
            !CertifiedGeometry.TryGetUnitDirection(Axis, out axis))
            return false;
        offset = Start.OffsetFrom(Center);
        radius = offset.Subtract(axis.Scale(offset.Dot(axis))).Length;
        return double.IsFinite(radius) && double.IsFinite(offset.Length);
    }
}

/// <summary>A line or circular rotation traversed by a sweep.</summary>
public readonly record struct SweepPathSegment
{
    /// <summary>Creates a sweep segment traversing a line.</summary>
    public SweepPathSegment(LineSegment3d line) => Line = line;

    /// <summary>Creates a sweep segment rotating its start around an axis.</summary>
    public SweepPathSegment(SweepPathRotation rotation) => Rotation = rotation;

    /// <summary>The line when this segment is linear.</summary>
    public LineSegment3d? Line { get; }

    /// <summary>The rotation when this segment is circular.</summary>
    public SweepPathRotation? Rotation { get; }

    /// <summary>Gets the segment length, or returns false if its data does not define a finite length.</summary>
    public bool TryGetLength(out double length)
    {
        length = 0;
        if (Line is { } line)
            length = line.End.OffsetFrom(line.Start).Length;
        else if (Rotation is { AngleRadians: >= 0 } rotation && rotation.TryReadGeometry(out _, out _, out var radius))
            length = radius * rotation.AngleRadians;
        else
            return false;
        if (double.IsFinite(length))
            return true;
        length = 0;
        return false;
    }
}

public static partial class SweepPathQueries
{
    /// <summary>Checks that each segment is long enough, and neighboring endpoints and directions agree.</summary>
    /// <param name="segments">The lines and rotations in traversal order.</param>
    /// <param name="gapTolerance">The finite nonnegative distance tolerance at joints.</param>
    /// <param name="turnTolerance">The finite nonnegative tolerance on one minus the tangent cosine.</param>
    /// <param name="minimumLength">The finite nonnegative lower limit for each line length or rotation radius.</param>
    /// <returns>The verdict and, if undecided, the first inconclusive comparison.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is negative or nonfinite.</exception>
    public static (ToleranceVerdict Verdict, SweepPathDoubt? Doubt) CheckSegmentJoins(ReadOnlySpan<SweepPathSegment> segments,
        double gapTolerance = 1e-9, double turnTolerance = 1e-12, double minimumLength = 1e-12)
    {
        CertifiedGeometry.ValidateTolerance(gapTolerance);
        CertifiedGeometry.ValidateTolerance(turnTolerance);
        CertifiedGeometry.ValidateTolerance(minimumLength);
        return EvaluateSegmentJoins(segments, gapTolerance, turnTolerance, minimumLength, null);
    }

    /// <summary>Classifies an open path of two or more ordered line segments and circular arcs.</summary>
    /// <param name="path">The directed curves in traversal order.</param>
    /// <param name="gapTolerance">The finite nonnegative distance tolerance at joints.</param>
    /// <param name="turnTolerance">The finite nonnegative tolerance on one minus the tangent cosine.</param>
    /// <param name="minimumLength">The finite nonnegative lower limit for each line length or arc radius.</param>
    /// <param name="closureTolerance">The finite nonnegative distance the two terminal points must exceed.</param>
    /// <returns>The verified segments, or the reason the shape could not be established.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is negative or nonfinite.</exception>
    public static SweepPathResult<ImmutableArray<SweepPathSegment>> ClassifySegmented(ReadOnlySpan<ICurve3d> path,
        double gapTolerance = 1e-9, double turnTolerance = 1e-12, double minimumLength = 1e-12, double closureTolerance = 1e-6)
    {
        CertifiedGeometry.ValidateTolerance(gapTolerance);
        CertifiedGeometry.ValidateTolerance(turnTolerance);
        CertifiedGeometry.ValidateTolerance(minimumLength);
        CertifiedGeometry.ValidateTolerance(closureTolerance);
        var ordered = ReadSegmentedPath(path);
        if (ordered.IsDefault)
            return new(ToleranceVerdict.No);
        var result = EvaluateSegmentJoins(ordered.AsSpan(), gapTolerance, turnTolerance, minimumLength, closureTolerance);
        return result.Verdict == ToleranceVerdict.Yes ? new(ToleranceVerdict.Yes, ordered) : new(result.Verdict, Doubt: result.Doubt);
    }

    internal static ImmutableArray<SweepPathSegment> ReadClosedSegmented(ReadOnlySpan<ICurve3d> path)
    {
        var ordered = ReadSegmentedPath(path);
        return !ordered.IsDefault && HasClosedSegmentJoins(ordered.AsSpan(), 1e-9, 1e-12, 1e-12) ? ordered : default;
    }

    internal static bool HasClosedSegmentJoins(ReadOnlySpan<SweepPathSegment> segments,
        double gapTolerance, double turnTolerance, double minimumLength) =>
        EvaluateSegmentJoins(segments, gapTolerance, turnTolerance, minimumLength, null, closeLoop: true).Verdict ==
        ToleranceVerdict.Yes;

    private static ImmutableArray<SweepPathSegment> ReadSegmentedPath(ReadOnlySpan<ICurve3d> path)
    {
        if (path.Length < 2)
            return default;

        var segments = ImmutableArray.CreateBuilder<SweepPathSegment>(path.Length);
        foreach (var piece in path)
        {
            switch (piece)
            {
                case LineSegment3d line:
                    segments.Add(new(line));
                    break;
                case CircularArc3d arc when arc.HasSweepGeometry:
                    var circle = arc.Circle;
                    segments.Add(new(new SweepPathRotation(circle.Evaluate(arc.StartAngleRadians), circle.Center,
                        circle.Frame.ZAxis, arc.SweepAngle)));
                    break;
                default:
                    return default;
            }
        }

        return segments.MoveToImmutable();
    }

    /// <summary>Checks all adjacent endpoint pairs, including the last end and the first start.</summary>
    /// <param name="path">The curves ordered around the proposed loop. An empty path yields no.</param>
    /// <param name="gapTolerance">The finite nonnegative endpoint distance tolerance.</param>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    public static ToleranceVerdict CompareClosedLoop(ReadOnlySpan<ICurve3d> path, double gapTolerance = 1e-9)
    {
        CertifiedGeometry.ValidateTolerance(gapTolerance);
        if (path.IsEmpty)
            return ToleranceVerdict.No;

        var verdict = ToleranceVerdict.Yes;
        for (var i = 0; i < path.Length; i++)
            verdict = CertifiedGeometry.And(verdict, CompareEndToStart(path[i], path[(i + 1) % path.Length], gapTolerance));
        return verdict;
    }

    private static (ToleranceVerdict Verdict, SweepPathDoubt? Doubt) EvaluateSegmentJoins(ReadOnlySpan<SweepPathSegment> segments,
        double gapTolerance, double turnTolerance, double minimumLength, double? closureTolerance, bool closeLoop = false)
    {
        if (segments.IsEmpty)
            return (ToleranceVerdict.No, null);
        SweepPathDoubt? doubt = null;
        var first = default(SegmentWitness);
        var previous = default(SegmentWitness);
        for (var i = 0; i < segments.Length; i++)
        {
            if (!TryReadSegment(segments[i], out var current) ||
                !Need(current.LengthOrRadius.Above(minimumLength), i, SweepPathCheck.Length, ref doubt))
                return (ToleranceVerdict.No, null);
            if (i == 0)
                first = current;
            else
            {
                var gap = DistanceWithEndError(current.Start, previous);
                var turn = CertifiedGeometry.OneMinusDotUnitVectors(current.Leaving, previous.Arriving, current.LeavingError, previous.ArrivingError);
                if (!Need(gap.AtMost(gapTolerance), i, SweepPathCheck.Gap, ref doubt) ||
                    !Need(turn.AtMost(turnTolerance), i, SweepPathCheck.Turn, ref doubt))
                    return (ToleranceVerdict.No, null);
            }
            previous = current;
        }

        if (closureTolerance is { } closure &&
            !Need(DistanceWithEndError(first.Start, previous).Above(closure), segments.Length - 1, SweepPathCheck.Open, ref doubt))
            return (ToleranceVerdict.No, null);
        if (closeLoop)
        {
            var gap = DistanceWithEndError(first.Start, previous);
            var turn = CertifiedGeometry.OneMinusDotUnitVectors(first.Leaving, previous.Arriving,
                first.LeavingError, previous.ArrivingError);
            if (!Need(gap.AtMost(gapTolerance), segments.Length - 1, SweepPathCheck.Gap, ref doubt) ||
                !Need(turn.AtMost(turnTolerance), segments.Length - 1, SweepPathCheck.Turn, ref doubt))
                return (ToleranceVerdict.No, null);
        }
        return doubt is null ? (ToleranceVerdict.Yes, null) : (ToleranceVerdict.Undecided, doubt);
    }

    private static BoundedScalar DistanceWithEndError(Point3d start, SegmentWitness previous)
    {
        var distance = CertifiedGeometry.Distance(start, previous.End);
        return new(distance.Value, distance.ErrorBound + previous.EndError);
    }

    private static bool TryReadSegment(SweepPathSegment segment, out SegmentWitness witness)
    {
        witness = default;
        if (segment.Line is { } line)
        {
            if (!line.Start.IsFinite || !line.End.IsFinite || !TryGetDirection(line, out var direction, out var error))
                return false;
            witness = new(line.Start, line.End, 0, direction, error, direction, error, CertifiedGeometry.Distance(line.Start, line.End));
            return true;
        }

        if (segment.Rotation is not { } arc || !arc.TryReadGeometry(out var axis, out var offset, out var radius) ||
            !(arc.AngleRadians > 0 && arc.AngleRadians <= Math.Tau * (1 + 1e-12)))
            return false;

        var tangent = axis.Cross(offset);
        if (!CertifiedGeometry.TryGetUnitDirection(tangent, out var leaving))
            return false;
        var rotation = Transform3d.Identity.Rotate(axis, arc.AngleRadians);
        var end = arc.Center.Along(rotation.Transform(offset), 1);
        if (!end.IsFinite || !CertifiedGeometry.TryGetUnitDirection(rotation.Transform(leaving), out var arriving))
            return false;

        var unitError = CertifiedGeometry.UnitComponentError;
        var length = offset.Length;
        var gamma1 = CertifiedGeometry.Gamma(1);
        var gamma2 = CertifiedGeometry.Gamma(2);
        var tangentError = (2 * unitError + 2 * gamma1 + gamma2) * length * (1 + CertifiedGeometry.Gamma(5)) * (1 + gamma2);
        var leavingError = CertifiedGeometry.GetUnitComponentError(tangentError, tangent.Length);
        var arrivingError = leavingError + RotationError(default, 1) + unitError;
        var radiusBound = new BoundedScalar(radius, (CertifiedGeometry.Gamma(9) + 4 * unitError) * length);
        witness = new(arc.Start, end, RotationError(arc.Center, length), leaving, leavingError, arriving, arrivingError, radiusBound);
        return true;
    }

    private static double RotationError(Point3d center, double offsetLength) =>
        256 * CertifiedGeometry.UnitComponentError * offsetLength +
        4 * CertifiedGeometry.Gamma(1) * (center.OffsetFrom(default).Length + offsetLength);

    private readonly record struct SegmentWitness(Point3d Start, Point3d End, double EndError, Vector3d Leaving,
        double LeavingError, Vector3d Arriving, double ArrivingError, BoundedScalar LengthOrRadius);
}
