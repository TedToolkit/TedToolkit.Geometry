namespace TedToolkit.Geometry;

/// <summary>A rounded distance and a proved upper bound on its absolute error.</summary>
/// <param name="Value">The evaluated distance in model units.</param>
/// <param name="ErrorBound">The upper bound on its absolute error, in the same units.</param>
public readonly record struct DistanceWithError(double Value, double ErrorBound);

/// <summary>
/// A position in three-dimensional Euclidean space.
/// </summary>
/// <param name="X">The X coordinate.</param>
/// <param name="Y">The Y coordinate.</param>
/// <param name="Z">The Z coordinate.</param>
public readonly record struct Point3d(double X, double Y, double Z)
{
    /// <summary>Returns the signed projection of the displacement from an origin onto a direction.</summary>
    /// <param name="origin">The reference position.</param>
    /// <param name="direction">The projection direction. A nonunit direction scales the result by its length.</param>
    /// <returns>The dot product of the displacement and the direction.</returns>
    public double GetSignedProjection(Point3d origin, Vector3d direction) => OffsetFrom(origin).Dot(direction);

    /// <summary>Measures the Euclidean distance and certifies its rounding error.</summary>
    /// <param name="other">The second point.</param>
    /// <param name="distance">The rounded distance and absolute error bound on success.</param>
    /// <returns>True when the points, sum of squares, and error bound are finite.</returns>
    public bool TryGetDistance(Point3d other, out DistanceWithError distance)
    {
        // SolidCore query/api_queries.rs::point_distance.
        distance = default;
        if (!IsFinite || !other.IsFinite)
            return false;
        if (this == other)
            return true;
        var value = Math.Sqrt(OffsetFrom(other).LengthSquared);
        var bounds = (new RoundedVector3d(this) - new RoundedVector3d(other)).Length();
        var error = Math.BitIncrement(Math.Max(bounds.High - value, value - bounds.Low));
        if (!(double.IsFinite(value) && double.IsFinite(error)))
            return false;
        distance = new(value, Math.Max(0, error));
        return true;
    }

    /// <summary>Tests whether two tolerance balls meet and grows the ball around this point to contain both.</summary>
    /// <param name="other">The other center.</param>
    /// <param name="tolerance">This point's finite nonnegative tolerance.</param>
    /// <param name="otherTolerance">The other point's finite nonnegative tolerance.</param>
    /// <param name="mergedTolerance">The radius around this point on success. It can exceed the finite range.</param>
    /// <returns>True when the closed balls intersect.</returns>
    public bool TryGetMergedTolerance(Point3d other, double tolerance, double otherTolerance, out double mergedTolerance)
    {
        // SolidCore query/vertex_meet.rs::points_meet.
        mergedTolerance = 0;
        if (!IsFinite || !other.IsFinite || !(tolerance >= 0 && otherTolerance >= 0) ||
            !double.IsFinite(tolerance) || !double.IsFinite(otherTolerance))
            return false;
        var distance = OffsetFrom(other).Length;
        var reach = tolerance + otherTolerance;
        if (double.IsPositiveInfinity(distance) && double.IsPositiveInfinity(reach))
        {
            var halfGap = new Vector3d(X * .5 - other.X * .5, Y * .5 - other.Y * .5, Z * .5 - other.Z * .5);
            if (halfGap.Length > tolerance * .5 + otherTolerance * .5)
                return false;
        }
        else if (distance > reach)
            return false;
        mergedTolerance = Math.Max(tolerance, otherTolerance + distance);
        return true;
    }

    internal bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);

    internal Vector3d OffsetFrom(Point3d origin) => new(X - origin.X, Y - origin.Y, Z - origin.Z);

    internal Point3d Along(Vector3d direction, double parameter) =>
        new(X + parameter * direction.X, Y + parameter * direction.Y, Z + parameter * direction.Z);

    internal Point3d Midpoint(Point3d other) =>
        new(Average(X, other.X), Average(Y, other.Y), Average(Z, other.Z));

    private static double Average(double first, double second)
    {
        var sum = first + second;
        return double.IsFinite(sum) ? sum / 2 : first / 2 + second / 2;
    }

    internal double MaximumMagnitude => Math.Max(Math.Abs(X), Math.Max(Math.Abs(Y), Math.Abs(Z)));
}
