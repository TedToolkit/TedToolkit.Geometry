namespace TedToolkit.Geometry;

/// <summary>Represents the sphere identified by a ball-patch face label.</summary>
/// <remarks>The face's spline support supplies its U and V coordinates and evaluation.</remarks>
public readonly record struct BallPatchLabel : IBrepFaceLabel
{
    /// <summary>Creates a label with the sphere center and radius.</summary>
    /// <param name="center">The finite sphere center.</param>
    /// <param name="radius">The finite positive sphere radius.</param>
    /// <exception cref="ArgumentException">The center or radius is invalid.</exception>
    public BallPatchLabel(Point3d center, double radius)
    {
        if (!center.IsFinite)
            throw new ArgumentException("The sphere center must be finite.", nameof(center));
        RadialSurfaceEvaluation.RequirePositiveRadius(radius, nameof(radius));
        Center = center;
        Radius = radius;
    }

    /// <summary>Gets the sphere center.</summary>
    public Point3d Center { get; }

    /// <summary>Gets the sphere radius.</summary>
    public double Radius { get; }
}
