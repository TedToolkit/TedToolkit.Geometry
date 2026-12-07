namespace TedToolkit.Geometry.Record;

/// <summary>The portable Cartesian point and partial derivatives of a surface through order two.</summary>
/// <param name="Position">The evaluated surface point.</param>
/// <param name="U">The first U derivative.</param>
/// <param name="V">The first V derivative.</param>
/// <param name="UU">The second U derivative.</param>
/// <param name="UV">The mixed derivative.</param>
/// <param name="VV">The second V derivative.</param>
public readonly record struct SurfaceDerivativesRecord(Coordinate3 Position, Coordinate3 U, Coordinate3 V,
    Coordinate3 UU, Coordinate3 UV, Coordinate3 VV);

/// <summary>The portable position and support of a boundary match.</summary>
/// <param name="Position">The target boundary point.</param>
/// <param name="Tangent">The original boundary tangent.</param>
/// <param name="Normal">The oriented target normal.</param>
/// <param name="Support">The derivatives of the target support surface.</param>
/// <param name="IsCorner">Whether the point supplies position alone.</param>
public readonly record struct BoundaryMatchTargetRecord(Coordinate3 Position, Coordinate3 Tangent, Coordinate3 Normal,
    SurfaceDerivativesRecord Support, bool IsCorner = false);
