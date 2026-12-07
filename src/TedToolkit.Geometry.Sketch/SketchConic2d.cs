namespace TedToolkit.Geometry.Sketch;

/// <summary>Binds a rational quadratic span to three sketch points.</summary>
/// <param name="Start">The zero-based index of the first endpoint.</param>
/// <param name="Apex">The zero-based index of the middle control point.</param>
/// <param name="End">The zero-based index of the second endpoint.</param>
/// <param name="Rho">The shape, strictly between 10⁻⁶ and 1 − 10⁻⁶. A value of one half gives a quadratic parabola.</param>
public readonly record struct SketchConic2d(int Start, int Apex, int End, double Rho)
{
    internal bool UsesPoint(int point) => Start == point || Apex == point || End == point;
}
