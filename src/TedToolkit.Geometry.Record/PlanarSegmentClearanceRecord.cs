namespace TedToolkit.Geometry.Record;

/// <summary>A planar convex obstacle with four corners in boundary order.</summary>
public readonly record struct PlanarQuadrilateralRecord(Coordinate2 A, Coordinate2 B, Coordinate2 C, Coordinate2 D);

/// <summary>A remaining line segment and the planar distance to its start along the original line.</summary>
public readonly record struct PlanarClearancePieceRecord(ProfileLineRecord Segment, double Distance);
