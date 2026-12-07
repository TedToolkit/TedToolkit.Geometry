namespace TedToolkit.Geometry.Sketch;

/// <summary>Represents a relation between the directions or endpoints of two finite sketch segments.</summary>
public enum SegmentRelationKind
{
    /// <summary>Holds the segments parallel, including opposite directions.</summary>
    Parallel,

    /// <summary>Holds the segments at a right angle in either orientation.</summary>
    Perpendicular,

    /// <summary>Holds both endpoints of the second segment on the supporting line of the first.</summary>
    Collinear,

    /// <summary>Holds the endpoint distances of the two segments equal.</summary>
    EqualLength,

    /// <summary>Holds a directed angle from the first segment to the second.</summary>
    Angle,

    /// <summary>Holds the two supporting lines as reflections about a third segment.</summary>
    Symmetric,
}

/// <summary>Addresses two segment indices in one solve request.</summary>
/// <param name="Kind">The relation to satisfy.</param>
/// <param name="First">The zero-based index of the first segment.</param>
/// <param name="Second">The zero-based index of the second segment.</param>
public readonly record struct SegmentRelation2d(SegmentRelationKind Kind, int First, int Second)
{
    /// <summary>Gets the driving angle in radians for an angle relation.</summary>
    public double Value { get; init; }

    /// <summary>Gets whether the driving angle is measured from the opposite direction of the first segment.</summary>
    public bool Flip { get; init; }

    /// <summary>Gets the zero-based reflection-axis segment index for <see cref="SegmentRelationKind.Symmetric"/>.</summary>
    public int Axis { get; init; } = -1;
}
