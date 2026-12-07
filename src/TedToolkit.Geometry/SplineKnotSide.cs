namespace TedToolkit.Geometry;

/// <summary>Chooses the adjacent span when evaluating at an interior spline knot.</summary>
public enum SplineKnotSide
{
    /// <summary>Uses the span at smaller parameter values.</summary>
    Left,
    /// <summary>Uses the span at larger parameter values.</summary>
    Right,
}
