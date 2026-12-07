// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the straight and round path proofs in curve/path.rs.

namespace TedToolkit.Geometry;

/// <summary>The comparison that left a sweep path classification undecided.</summary>
public enum SweepPathCheck
{
    /// <summary>The distance between neighboring endpoints.</summary>
    Gap,
    /// <summary>The length of a piece or of the full path chord.</summary>
    Length,
    /// <summary>Whether a segment goes forward along the path chord.</summary>
    Forward,
    /// <summary>The distance from an endpoint to the path chord's supporting line.</summary>
    OffLine,
    /// <summary>Whether an arc lies on the first arc's oriented circle.</summary>
    Circle,
    /// <summary>Whether an arc ends at the accumulated angle on the first circle.</summary>
    Reached,
    /// <summary>Whether the arriving and departing tangents at a joint agree.</summary>
    Turn,
    /// <summary>Whether the first and last endpoints are far enough apart for an open path.</summary>
    Open,
}

/// <summary>The first undecided comparison in a path with no disproved comparison.</summary>
/// <param name="PieceIndex">The zero-based index of the piece being checked.</param>
/// <param name="Check">The undecided comparison.</param>
public readonly record struct SweepPathDoubt(int PieceIndex, SweepPathCheck Check);

/// <summary>A certified sweep path classification.</summary>
/// <param name="Verdict">Whether the path is proved to have the queried shape.</param>
/// <param name="Geometry">The reduced geometry when the verdict is yes.</param>
/// <param name="Doubt">The first undecided comparison, if available.</param>
public readonly record struct SweepPathResult<T>(ToleranceVerdict Verdict, T? Geometry = null, SweepPathDoubt? Doubt = null)
    where T : struct;

/// <summary>The first arc's center, its oriented unit axis, and the accumulated counterclockwise angle in radians.</summary>
public readonly record struct CircularSweepPath(Point3d Center, Vector3d Axis, double AngleRadians);

/// <summary>Certified queries for sweep paths and their joints.</summary>
public static partial class SweepPathQueries
{
    /// <summary>Compares the distance from the end of one curve to the start of the next.</summary>
    /// <param name="first">The curve whose end is evaluated from inside its domain.</param>
    /// <param name="second">The curve whose start is evaluated from inside its domain.</param>
    /// <param name="tolerance">The finite nonnegative distance tolerance.</param>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public static ToleranceVerdict CompareEndToStart(ICurve3d first, ICurve3d second, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        CertifiedGeometry.ValidateTolerance(tolerance);
        return CertifiedGeometry.Distance(first.Evaluate(first.DomainEnd, SplineKnotSide.Left),
            second.Evaluate(second.DomainStart, SplineKnotSide.Right)).AtMost(tolerance);
    }

    /// <summary>Proves that ordered line segments follow their common endpoint chord, within the supplied tolerances.</summary>
    /// <param name="path">The directed segments in traversal order.</param>
    /// <param name="gapTolerance">The finite nonnegative distance allowed at joints and from the chord.</param>
    /// <param name="minimumLength">The finite nonnegative lower limit that each length must exceed.</param>
    /// <returns>The certified classification and, when proved, the chord from the first start to the last end.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is negative or nonfinite.</exception>
    public static SweepPathResult<LineSegment3d> ClassifyStraight(ReadOnlySpan<LineSegment3d> path,
        double gapTolerance = 1e-9, double minimumLength = 1e-12)
    {
        CertifiedGeometry.ValidateTolerance(gapTolerance);
        CertifiedGeometry.ValidateTolerance(minimumLength);
        if (path.IsEmpty)
            return new(ToleranceVerdict.No);

        SweepPathDoubt? doubt = null;
        for (var i = 0; i < path.Length; i++)
        {
            var segment = path[i];
            if (!segment.Start.IsFinite || !segment.End.IsFinite ||
                i > 0 && !Need(CertifiedGeometry.Distance(segment.Start, path[i - 1].End).AtMost(gapTolerance), i, SweepPathCheck.Gap, ref doubt) ||
                !Need(CertifiedGeometry.Distance(segment.End, segment.Start).Above(minimumLength), i, SweepPathCheck.Length, ref doubt))
                return new(ToleranceVerdict.No);
        }

        var chord = new LineSegment3d(path[0].Start, path[^1].End);
        if (!Need(CertifiedGeometry.Distance(chord.End, chord.Start).Above(minimumLength), path.Length - 1, SweepPathCheck.Length, ref doubt) ||
            !TryGetDirection(chord, out var axis, out var axisError))
            return new(ToleranceVerdict.No);

        for (var i = 0; i < path.Length; i++)
        {
            var segment = path[i];
            if (!TryGetDirection(segment, out var direction, out var directionError) ||
                !Need(CertifiedGeometry.DotUnitVectors(direction, axis, directionError, axisError).Above(0), i, SweepPathCheck.Forward, ref doubt) ||
                !Need(DistanceFromLine(segment.Start, chord.Start, axis, axisError).AtMost(gapTolerance), i, SweepPathCheck.OffLine, ref doubt) ||
                !Need(DistanceFromLine(segment.End, chord.Start, axis, axisError).AtMost(gapTolerance), i, SweepPathCheck.OffLine, ref doubt))
                return new(ToleranceVerdict.No);
        }

        return doubt is null ? new(ToleranceVerdict.Yes, chord) : new(ToleranceVerdict.Undecided, Doubt: doubt);
    }

    /// <summary>Proves that ordered arcs follow the first oriented circle for no more than a full turn.</summary>
    /// <param name="path">The directed arcs in traversal order.</param>
    /// <param name="gapTolerance">The finite nonnegative distance allowed at joints and when comparing circles and positions.</param>
    /// <returns>The certified classification and the circular sweep data when proved.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public static SweepPathResult<CircularSweepPath> ClassifyCircular(ReadOnlySpan<CircularArc3d> path, double gapTolerance = 1e-9)
    {
        CertifiedGeometry.ValidateTolerance(gapTolerance);
        if (path.IsEmpty)
            return new(ToleranceVerdict.No);

        var first = path[0];
        var angle = first.StartAngleRadians;
        var size = Math.Abs(angle);
        var previousEnd = default(Point3d);
        SweepPathDoubt? doubt = null;
        for (var i = 0; i < path.Length; i++)
        {
            var arc = path[i];
            if (!arc.HasSweepGeometry ||
                !Need(first.CompareSupportingCircle(arc, gapTolerance).Circle, i, SweepPathCheck.Circle, ref doubt))
                return new(ToleranceVerdict.No);

            var start = arc.Circle.Evaluate(arc.StartAngleRadians);
            if (i > 0 && !Need(CertifiedGeometry.Distance(start, previousEnd).AtMost(gapTolerance), i, SweepPathCheck.Gap, ref doubt))
                return new(ToleranceVerdict.No);

            angle += arc.SweepAngle;
            size += arc.SweepAngle;
            previousEnd = arc.Circle.Evaluate(arc.EndAngleRadians);
            if (!Need(first.ComparePointAtAngle(previousEnd, angle, CertifiedGeometry.Gamma(i + 2) * size, gapTolerance),
                    i, SweepPathCheck.Reached, ref doubt))
                return new(ToleranceVerdict.No);
        }

        var width = angle - first.StartAngleRadians;
        if (!(width <= Math.Tau * (1 + 1e-12)))
            return new(ToleranceVerdict.No);
        return doubt is null ? new(ToleranceVerdict.Yes, new CircularSweepPath(first.Circle.Center, first.Circle.Frame.ZAxis, width))
            : new(ToleranceVerdict.Undecided, Doubt: doubt);
    }

    private static bool Need(ToleranceVerdict verdict, int index, SweepPathCheck check, ref SweepPathDoubt? doubt)
    {
        if (verdict == ToleranceVerdict.Undecided)
            doubt ??= new(index, check);
        return verdict != ToleranceVerdict.No;
    }

    private static bool TryGetDirection(LineSegment3d segment, out Vector3d direction, out double error)
    {
        var offset = segment.End.OffsetFrom(segment.Start);
        var length = offset.Length;
        error = CertifiedGeometry.GetUnitComponentError(CertifiedGeometry.Gamma(1) * length, length);
        return CertifiedGeometry.TryGetUnitDirection(offset, out direction);
    }

    private static BoundedScalar DistanceFromLine(Point3d point, Point3d origin, Vector3d direction, double directionError)
    {
        var offset = point.OffsetFrom(origin);
        var distance = offset.Cross(direction).Length;
        var length = offset.Length * (1 + CertifiedGeometry.Gamma(5));
        var rounding = CertifiedGeometry.Gamma(4);
        var bound = (CertifiedGeometry.Gamma(1) + 2 * directionError + 4 * CertifiedGeometry.Gamma(2)) * length * (1 + rounding)
            + rounding * distance + 1e-161;
        return new(distance, bound);
    }
}
