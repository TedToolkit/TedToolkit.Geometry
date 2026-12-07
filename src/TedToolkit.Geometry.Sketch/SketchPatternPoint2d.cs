namespace TedToolkit.Geometry.Sketch;

/// <summary>Places a pattern offset in the frame of a directed sketch segment.</summary>
/// <param name="Segment">The zero-based index of the reference segment.</param>
/// <param name="Offset">The distances along the segment and along its left normal.</param>
public readonly record struct SketchPatternDirection2d(int Segment, Vector2d Offset);

/// <summary>Relates a planar copy point to its source by rotation and translation.</summary>
/// <param name="Seed">The zero-based source point index.</param>
/// <param name="Copy">The zero-based instance point index.</param>
public readonly record struct SketchPatternPoint2d(int Seed, int Copy)
{
    /// <summary>Gets or initializes the center point index, or minus one for the origin.</summary>
    public int Center { get; init; } = -1;

    /// <summary>Gets or initializes the rotation in radians about the center.</summary>
    public double Angle { get; init; }

    /// <summary>Gets or initializes the translation in sketch coordinates.</summary>
    public Vector2d Offset { get; init; }

    /// <summary>Gets or initializes the first live segment direction contributing to the translation.</summary>
    public SketchPatternDirection2d? FirstDirection { get; init; }

    /// <summary>Gets or initializes the second live segment direction contributing to the translation.</summary>
    public SketchPatternDirection2d? SecondDirection { get; init; }
}
