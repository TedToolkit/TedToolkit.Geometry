namespace TedToolkit.Geometry;

/// <summary>Identifies the closed parameter directions present at a seam query.</summary>
[Flags]
public enum SurfaceSeamDirections
{
    /// <summary>Neither parameter has an opposite seam representative.</summary>
    None = 0,
    /// <summary>The query has an opposite representative across the U range.</summary>
    U = 1,
    /// <summary>The query has an opposite representative across the V range.</summary>
    V = 2,
    /// <summary>Both parameter directions have opposite representatives.</summary>
    Both = U | V,
}
