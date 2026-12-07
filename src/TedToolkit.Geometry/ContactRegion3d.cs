// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts DeclaredContact in SolidCore's topology/proto_topology/p1/proto.rs.

namespace TedToolkit.Geometry;

/// <summary>Models the uncertainty of a geometric contact by the points within a radius of a segment.</summary>
/// <param name="Axis">The enclosed portion of the contact axis. It can be a point.</param>
/// <param name="Radius">The finite nonnegative transverse tolerance.</param>
public readonly record struct ContactRegion3d(LineSegment3d Axis, double Radius)
{
    /// <summary>Creates a spherical region for an isolated contact.</summary>
    public static ContactRegion3d FromPoint(Point3d point, double tolerance) => new(new(point, point), tolerance);

    /// <summary>Creates a region enclosing the uncertainty of a contact along an edge.</summary>
    /// <param name="point">The finite point where the curves meet.</param>
    /// <param name="tolerance">The finite nonnegative transverse uncertainty.</param>
    /// <param name="direction">The nonzero finite edge direction.</param>
    /// <param name="captureDistance">The largest finite nonnegative reach along the edge.</param>
    /// <param name="enclosure">The certified reach and lateral departure, or null when only a spherical bound is known.</param>
    /// <returns>The region clipped along the edge by the capture distance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A geometric argument is invalid.</exception>
    /// <exception cref="ArithmeticException">The enclosing region exceeds the finite coordinate range.</exception>
    public static ContactRegion3d FromCrossing(Point3d point, double tolerance, Vector3d direction,
        double captureDistance, (double Reach, double Departure)? enclosure = null)
    {
        if (!point.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(point));
        if (!IsValidRadius(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!IsValidRadius(captureDistance))
            throw new ArgumentOutOfRangeException(nameof(captureDistance));
        if (!direction.TryNormalizeDirection(out var axis))
            throw new ArgumentOutOfRangeException(nameof(direction));
        if (enclosure is { } invalid && !(IsValidRadius(invalid.Reach) && IsValidRadius(invalid.Departure)))
            throw new ArgumentOutOfRangeException(nameof(enclosure));

        if (enclosure is not { } bound)
            return FromPoint(point, ReadRadius(tolerance, captureDistance));

        var reach = Math.Min(bound.Reach, captureDistance);
        var start = point.Along(axis, -reach);
        var end = point.Along(axis, reach);
        if (!start.IsFinite || !end.IsFinite)
            throw new ArithmeticException("The contact region exceeds the finite coordinate range.");
        return new(new(start, end), ReadRadius(tolerance, bound.Departure));

        static double ReadRadius(double a, double b)
        {
            var upper = ((RoundedInterval)a + b).High;
            if (!double.IsFinite(upper))
                throw new ArithmeticException("The contact radius exceeds the finite coordinate range.");
            return upper;
        }
    }

    /// <summary>Proves that a point belongs to the region using an outward distance bound to the segment.</summary>
    public bool Contains(Point3d point) => IsValid && point.IsFinite &&
        (point == Axis.Start || point == Axis.End || CurveProximity.ReadChordDistance(new(point), Axis.Start, Axis.End) <= Radius);

    /// <summary>Tests whether the two uncertainty regions can represent the same contact.</summary>
    /// <param name="other">The other contact region.</param>
    /// <param name="contactTolerance">The minimum finite nonnegative coincidence radius.</param>
    /// <returns>Whether the regions are valid and cannot be proved apart under the coincidence rule.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The contact tolerance is invalid.</exception>
    public bool MayCoincideWith(ContactRegion3d other, double contactTolerance = Brep.DefaultTolerance)
    {
        if (!IsValidRadius(contactTolerance))
            throw new ArgumentOutOfRangeException(nameof(contactTolerance));
        if (!IsValid || !other.IsValid)
            return false;
        var scale = Math.Max(Math.Max(Axis.Start.MaximumMagnitude, Axis.End.MaximumMagnitude),
            Math.Max(other.Axis.Start.MaximumMagnitude, other.Axis.End.MaximumMagnitude));
        var separation = Math.Max(GetSeparationLowerBound(Axis, other.Axis), GetSeparationLowerBound(other.Axis, Axis));
        return CoincidenceTolerance.IsWithinCoincidence(separation, Radius, other.Radius, scale, contactTolerance);
    }

    private static double GetSeparationLowerBound(LineSegment3d first, LineSegment3d second)
    {
        Span<(double FirstParameter, double SecondParameter, double Distance)> candidates = stackalloc (double, double, double)[2];
        var count = first.GetClosestPairs(second, candidates);
        if (count == 0)
            return 0;
        var best = candidates[0];
        var difference = first.Evaluate(best.FirstParameter).OffsetFrom(second.Evaluate(best.SecondParameter));
        if (!difference.TryNormalizeDirection(out var direction))
            return 0;

        // The estimated pair only chooses a projection axis. The separation of the two
        // projected intervals is a lower bound even when the estimated pair is inaccurate.
        var normal = new RoundedVector3d(direction);
        var origin = new RoundedVector3d(second.Start);
        var a = (new RoundedVector3d(first.Start) - origin).Dot(normal);
        var b = (new RoundedVector3d(first.End) - origin).Dot(normal);
        var d = (new RoundedVector3d(second.End) - origin).Dot(normal);
        var gap = Math.Max(0, Math.Max(((RoundedInterval)Math.Min(a.Low, b.Low) - Math.Max(0, d.High)).Low,
            ((RoundedInterval)Math.Min(0, d.Low) - Math.Max(a.High, b.High)).Low));
        var lower = ((RoundedInterval)gap / normal.Length()).Low;
        return lower > 0 ? lower : 0;
    }

    private bool IsValid => Axis.Start.IsFinite && Axis.End.IsFinite && IsValidRadius(Radius);

    private static bool IsValidRadius(double radius) => radius >= 0 && double.IsFinite(radius);
}
