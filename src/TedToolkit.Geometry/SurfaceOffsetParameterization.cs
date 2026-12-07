namespace TedToolkit.Geometry;

/// <summary>How a spline surface offset assigns parameters to its samples.</summary>
public enum SurfaceOffsetParameterization
{
    /// <summary>Interpolates the offset samples at the original surface parameters.</summary>
    Inherited,
    /// <summary>Fits the offset samples using averaged chord-length parameters.</summary>
    ChordLength,
    /// <summary>Fits the offset samples using averaged square roots of chord lengths.</summary>
    Centripetal,
    /// <summary>Fits the offset samples using evenly spaced parameters.</summary>
    Uniform,
}
