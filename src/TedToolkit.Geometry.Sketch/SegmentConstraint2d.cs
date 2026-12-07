namespace TedToolkit.Geometry.Sketch;

/// <summary>Represents a driving constraint on a finite sketch segment.</summary>
public enum SegmentConstraintKind
{
    /// <summary>Holds the endpoint distance equal to the driving value.</summary>
    Length,

    /// <summary>Holds the Y coordinates of the endpoints equal.</summary>
    Horizontal,

    /// <summary>Holds the X coordinates of the endpoints equal.</summary>
    Vertical,

    /// <summary>Holds the angle from the positive X axis to the directed segment.</summary>
    Angle,
}

/// <summary>Represents a constraint that refers to a segment by its index in a solve request.</summary>
/// <param name="Kind">The constraint to satisfy.</param>
/// <param name="Segment">The zero-based index of the segment.</param>
public readonly record struct SegmentConstraint2d(SegmentConstraintKind Kind, int Segment)
{
    /// <summary>Gets the target length in sketch units or the target axis angle in radians.</summary>
    public double Value { get; init; }
}
