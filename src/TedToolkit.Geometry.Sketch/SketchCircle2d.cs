namespace TedToolkit.Geometry.Sketch;

/// <summary>Represents a planar circle bound to a sketch point.</summary>
/// <param name="Center">The zero-based index of the center point.</param>
/// <param name="Radius">The radius in sketch units, from 10⁻⁹ through 10⁹.</param>
/// <param name="IsFixed">Whether both the center and radius are held during solving.</param>
public readonly record struct SketchCircle2d(int Center, double Radius, bool IsFixed = false);
