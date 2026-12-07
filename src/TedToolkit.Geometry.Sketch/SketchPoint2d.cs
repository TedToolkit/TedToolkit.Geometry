namespace TedToolkit.Geometry.Sketch;

/// <summary>Represents a point in the local coordinates of a planar sketch.</summary>
/// <param name="Position">The position in sketch units.</param>
/// <param name="IsFixed">Whether both coordinates are held at the supplied position during solving.</param>
public readonly record struct SketchPoint2d(Point2d Position, bool IsFixed = false);
