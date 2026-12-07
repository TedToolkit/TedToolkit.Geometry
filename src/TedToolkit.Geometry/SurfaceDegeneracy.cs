namespace TedToolkit.Geometry;

/// <summary>The sampled degeneracy of a surface rectangle.</summary>
public enum SurfaceDegeneracy
{
    /// <summary>The samples do not indicate a point or curve.</summary>
    None,
    /// <summary>The samples and scaled tangents fit a point.</summary>
    Point,
    /// <summary>The rectangle reduces to a curve.</summary>
    Curve,
}

/// <summary>Identifies corners of the active UV rectangle.</summary>
[Flags]
public enum SurfaceCorners
{
    /// <summary>No corner.</summary>
    None = 0,
    /// <summary>The minimum-U, minimum-V corner.</summary>
    MinimumUMinimumV = 1,
    /// <summary>The minimum-U, maximum-V corner.</summary>
    MinimumUMaximumV = 2,
    /// <summary>The maximum-U, minimum-V corner.</summary>
    MaximumUMinimumV = 4,
    /// <summary>The maximum-U, maximum-V corner.</summary>
    MaximumUMaximumV = 8,
}

/// <summary>The parameter and Cartesian position of a corner with parallel nonzero tangents.</summary>
/// <param name="Corner">The corner of the active rectangle.</param>
/// <param name="Parameters">The corner in UV coordinates.</param>
/// <param name="Position">The Cartesian point at the corner.</param>
public readonly record struct SurfaceFlatCorner3d(SurfaceCorners Corner, Point2d Parameters, Point3d Position);
