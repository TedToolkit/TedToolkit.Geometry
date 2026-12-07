using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>The exact support and trim information used to qualify one face for planar-face replacement.</summary>
/// <param name="Surface">The portable surface definition.</param>
/// <param name="Boundary">The complete homogeneous boundary controls, when available.</param>
/// <param name="HasLinearLoop">Whether the boundary is one loop of straight edges.</param>
/// <param name="EdgeCount">The number of edge uses across the face's loops.</param>
/// <param name="Closed">Whether the support was already identified as closed in either parameter direction.</param>
public sealed record FormSurfaceReplacementFaceRecord(SurfaceRecord Surface,
    ImmutableArray<HomogeneousCoordinate3> Boundary, bool HasLinearLoop, int EdgeCount, bool Closed = false);
