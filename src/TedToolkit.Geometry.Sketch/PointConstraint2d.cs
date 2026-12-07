namespace TedToolkit.Geometry.Sketch;

/// <summary>Represents a relation between two planar sketch points.</summary>
public enum PointConstraintKind
{
    /// <summary>Holds both coordinates equal.</summary>
    Coincident,

    /// <summary>Holds the Y coordinates equal.</summary>
    Horizontal,

    /// <summary>Holds the X coordinates equal.</summary>
    Vertical,

    /// <summary>Holds the Euclidean distance equal to the driving value.</summary>
    Distance,

    /// <summary>Holds the absolute difference between the X coordinates equal to the driving value.</summary>
    DistanceX,

    /// <summary>Holds the absolute difference between the Y coordinates equal to the driving value.</summary>
    DistanceY,
}

/// <summary>Represents a driving relation between points in one solve request.</summary>
/// <param name="Kind">The relation to satisfy.</param>
/// <param name="First">The zero-based index of the first point in the request.</param>
/// <param name="Second">The zero-based index of the second point in the request.</param>
public readonly record struct PointConstraint2d(PointConstraintKind Kind, int First, int Second)
{
    /// <summary>Gets the nonnegative driving distance in sketch units for a distance constraint.</summary>
    public double Value { get; init; }
}
