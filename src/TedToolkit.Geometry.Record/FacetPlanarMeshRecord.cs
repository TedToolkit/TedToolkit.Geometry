using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>A triangulated planar facet with indices into its original boundary points.</summary>
/// <param name="Positions">The outer ring points followed by each retained hole, in source order.</param>
/// <param name="Triangles">The triangles over <paramref name="Positions"/>.</param>
public sealed record FacetPlanarMeshRecord(ImmutableArray<Coordinate2> Positions, ImmutableArray<FacetTriangleRecord> Triangles);
