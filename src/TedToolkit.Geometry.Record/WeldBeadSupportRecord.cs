namespace TedToolkit.Geometry.Record;

/// <summary>An oriented support for a weld joint.</summary>
/// <param name="Surface">The support and its parameterization.</param>
/// <param name="ReverseSide">Whether the weld lies opposite to the surface normal crossed with the joint tangent.</param>
public sealed record WeldBeadSupportRecord(SurfaceRecord Surface, bool ReverseSide = false);
