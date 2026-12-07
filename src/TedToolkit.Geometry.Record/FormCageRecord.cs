using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>A portable directed quadrilateral in a form control cage.</summary>
/// <param name="A">The first control index.</param>
/// <param name="B">The second control index.</param>
/// <param name="C">The third control index.</param>
/// <param name="D">The fourth control index.</param>
public readonly record struct FormCageQuadRecord(int A, int B, int C, int D);

/// <summary>Stores the positions and oriented faces of a control cage without changing its indices.</summary>
/// <param name="Controls">The ordered control coordinates.</param>
/// <param name="Faces">The ordered control-index cycles.</param>
public sealed record FormCageRecord(ImmutableArray<Coordinate3> Controls, ImmutableArray<FormCageQuadRecord> Faces);
