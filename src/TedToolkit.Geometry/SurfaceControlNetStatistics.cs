namespace TedToolkit.Geometry;

/// <summary>Measures a rectangular set of Cartesian surface control points.</summary>
/// <param name="Corners">The four grid corners in (minimum U, minimum V), (maximum U, minimum V), (minimum U, maximum V), and (maximum U, maximum V) order.</param>
/// <param name="Bounds">The axis-aligned bounds of all controls in the grid.</param>
/// <param name="OrientedBounds">The bounds of the same controls in a basis obtained from their corner chords.</param>
/// <param name="ChordHeights">The maximum distance to the chord line among all U and V control polygons, respectively.</param>
/// <param name="TurningAnglesRadians">The maximum total turning angle, in radians, among all U and V control polygons, respectively.</param>
public readonly record struct SurfaceControlNetStatistics(
    (Point3d MinUMinV, Point3d MaxUMinV, Point3d MinUMaxV, Point3d MaxUMaxV) Corners,
    Bounds3d Bounds,
    PseudoBox3d OrientedBounds,
    (double U, double V) ChordHeights,
    (double U, double V) TurningAnglesRadians);
