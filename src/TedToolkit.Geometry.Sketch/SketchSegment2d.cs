namespace TedToolkit.Geometry.Sketch;

/// <summary>Represents a finite sketch segment whose endpoints are shared sketch points.</summary>
/// <param name="Start">The zero-based index of the start point.</param>
/// <param name="End">The zero-based index of the end point.</param>
/// <remarks>The endpoint indices must differ. Their positions may coincide.</remarks>
public readonly record struct SketchSegment2d(int Start, int End);
