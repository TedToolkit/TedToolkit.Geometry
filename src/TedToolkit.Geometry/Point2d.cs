namespace TedToolkit.Geometry;

/// <summary>A double-precision position in the plane.</summary>
/// <param name="X">The X coordinate, or U in a parameter domain.</param>
/// <param name="Y">The Y coordinate, or V in a parameter domain.</param>
public readonly record struct Point2d(double X, double Y)
{
    /// <summary>Gets the vector from <paramref name="origin"/> to this position.</summary>
    public Vector2d OffsetFrom(Point2d origin) => new(X - origin.X, Y - origin.Y);

    /// <summary>Gets the squared Euclidean distance to <paramref name="other"/>.</summary>
    public double DistanceSquaredTo(Point2d other) => OffsetFrom(other).LengthSquared;

    /// <summary>Gets the Euclidean distance to <paramref name="other"/>.</summary>
    public double DistanceTo(Point2d other) => OffsetFrom(other).Length;

    /// <summary>Determines whether a point is within a distance of this position, including the boundary.</summary>
    /// <param name="other">The position to compare.</param>
    /// <param name="maximumDistance">The nonnegative distance limit.</param>
    /// <returns>Whether the Euclidean distance is at most <paramref name="maximumDistance"/>.</returns>
    public bool IsWithinDistanceOf(Point2d other, double maximumDistance)
    {
        var offset = OffsetFrom(other);
        var x = Math.Abs(offset.X);
        var y = Math.Abs(offset.Y);
        return x <= maximumDistance && y <= maximumDistance &&
            double.Hypot(x, y) <= maximumDistance;
    }

    internal Point2d Along(Vector2d direction, double parameter) =>
        new(X + parameter * direction.X, Y + parameter * direction.Y);

    internal bool IsFinite => double.IsFinite(X) && double.IsFinite(Y);
}
