namespace TedToolkit.Geometry.Sketch;

/// <summary>Specifies a desired position for a point in a planar sketch.</summary>
/// <param name="Point">The zero-based index of the point.</param>
/// <param name="Position">The target position in sketch units.</param>
public readonly record struct SketchPointTarget2d(int Point, Point2d Position);
