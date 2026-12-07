namespace TedToolkit.Geometry.Sketch;

/// <summary>Represents a driving dimension on a circle or a relation between circles.</summary>
public enum CircleConstraintKind
{
    /// <summary>Holds the radius equal to the driving value.</summary>
    Radius,

    /// <summary>Holds twice the radius equal to the driving value.</summary>
    Diameter,

    /// <summary>Holds the centers of two circles coincident.</summary>
    Concentric,

    /// <summary>Holds the radii of two circles equal.</summary>
    EqualRadius,
}

/// <summary>Represents a constraint that addresses circles in one solve request.</summary>
/// <param name="Kind">The constraint to satisfy.</param>
/// <param name="First">The zero-based index of the circle.</param>
/// <param name="Second">The second circle index for a concentric or equal-radius relation.</param>
public readonly record struct CircleConstraint2d(CircleConstraintKind Kind, int First, int Second = -1)
{
    /// <summary>Gets the target in sketch units for a radius or diameter constraint.</summary>
    public double Value { get; init; }
}
