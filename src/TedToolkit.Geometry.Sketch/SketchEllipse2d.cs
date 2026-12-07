namespace TedToolkit.Geometry.Sketch;

/// <summary>Binds an ellipse to a center and an endpoint of its first semiaxis.</summary>
/// <param name="Center">The zero-based index of the center point.</param>
/// <param name="MajorAxisEnd">The zero-based index of the authored major-axis endpoint. This point also starts a turn.</param>
/// <param name="MinorRadius">The length of the perpendicular semiaxis in sketch units.</param>
/// <param name="IsFixed">Whether the center, axis endpoint, and perpendicular semiaxis are all fixed.</param>
public readonly record struct SketchEllipse2d(int Center, int MajorAxisEnd, double MinorRadius, bool IsFixed = false);

/// <summary>Sets the perpendicular semiaxis length of an ellipse.</summary>
/// <param name="Ellipse">The zero-based ellipse index.</param>
/// <param name="Value">The radius in sketch units.</param>
public readonly record struct EllipseRadiusConstraint2d(int Ellipse, double Value);
