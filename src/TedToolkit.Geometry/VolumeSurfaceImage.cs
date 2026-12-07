namespace TedToolkit.Geometry;

/// <summary>An exact rectangular surface image with the orientation inherited from the source surface.</summary>
/// <param name="Surface">The surface evaluated in the image parameters.</param>
/// <param name="Domain">The closed parameter rectangle that covers the image.</param>
/// <param name="IsReversed">Whether the oriented face normal is opposite to the surface's natural normal.</param>
public sealed record VolumeSurfaceImage(ISurface3d Surface, Bounds2d Domain, bool IsReversed);
