using System.Collections.Immutable;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>The STEP representation items emitted for a portable B-rep.</summary>
/// <param name="Solids">Solid representation item IDs in material-region order, including faceted B-rep items.</param>
/// <param name="SurfaceModel">The surface model instance containing the open shells, if present.</param>
/// <param name="Faces">The primary STEP face instance ID for each emitted face in input order.</param>
public sealed record StepBrepItems(ImmutableArray<ulong> Solids, ulong? SurfaceModel, ImmutableArray<ulong> Faces);
