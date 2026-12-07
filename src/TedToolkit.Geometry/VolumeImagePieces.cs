namespace TedToolkit.Geometry;

/// <summary>A closed curve image of a source subinterval under a volume map.</summary>
/// <param name="SourceInterval">The interval on the source curve.</param>
/// <param name="Image">The image curve in its own parameterization, following source traversal.</param>
public readonly record struct VolumeCurveImagePiece(ParameterInterval SourceInterval, ICurve3d Image);

/// <summary>A closed surface image of a source rectangle under a volume map.</summary>
/// <param name="SourceDomain">The rectangle in source UV coordinates.</param>
/// <param name="Image">The oriented image with its own UV coordinates.</param>
public readonly record struct VolumeSurfaceImagePiece(Bounds2d SourceDomain, VolumeSurfaceImage Image);
