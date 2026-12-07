namespace TedToolkit.Geometry.Sketch;

/// <summary>Replaces the value of one driving dimension in a planar sketch.</summary>
/// <param name="Constraint">The dimension address in the original request.</param>
/// <param name="Value">The new value in the dimension's existing units.</param>
public readonly record struct SketchDimensionEdit2d(SketchConstraintRef2d Constraint, double Value);
