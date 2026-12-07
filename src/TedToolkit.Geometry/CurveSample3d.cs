namespace TedToolkit.Geometry;

/// <summary>A spatial point sampled at a curve parameter.</summary>
/// <param name="Parameter">The parameter at which the point was evaluated.</param>
/// <param name="Point">The evaluated point.</param>
public readonly record struct CurveSample3d(double Parameter, Point3d Point);
