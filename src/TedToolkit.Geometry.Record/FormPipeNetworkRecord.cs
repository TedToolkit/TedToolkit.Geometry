using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>The portable start and end indices of a pipe path in its network.</summary>
/// <param name="Start">The index of the canonical starting node.</param>
/// <param name="End">The index of the canonical ending node.</param>
public readonly record struct FormPipeEndpointRecord(int Start, int End);

/// <summary>The portable geometry and connectivity of an ordered pipe network.</summary>
/// <param name="Paths">The cleaned paths in source order.</param>
/// <param name="Nodes">Canonical node positions in first-seen order.</param>
/// <param name="EndpointNodes">One pair of node indices per path.</param>
public sealed record FormPipeNetworkRecord(ImmutableArray<ImmutableArray<Coordinate3>> Paths, ImmutableArray<Coordinate3> Nodes,
    ImmutableArray<FormPipeEndpointRecord> EndpointNodes);

/// <summary>A portable sweep cage and the two ordered section rings.</summary>
/// <param name="Cage">The swept control geometry.</param>
/// <param name="StartRing">Indices of the first ring.</param>
/// <param name="EndRing">Indices of the last ring.</param>
/// <param name="StartTangent">The first unit tangent in the sweep direction.</param>
/// <param name="EndTangent">The last unit tangent in the sweep direction.</param>
public sealed record FormPipeSweepRecord(FormCageRecord Cage, ImmutableArray<int> StartRing, ImmutableArray<int> EndRing,
    Coordinate3 StartTangent, Coordinate3 EndTangent);

/// <summary>A portable collar of a pipe branch used when appending a junction.</summary>
/// <param name="Direction">The outward branch direction.</param>
/// <param name="Ring">Existing control indices in section order.</param>
/// <param name="Radius">The pipe radius at the ring.</param>
/// <param name="ReverseRing">Whether to consume the given ring in reverse order.</param>
public readonly record struct FormPipeJunctionPortRecord(Coordinate3 Direction, ImmutableArray<int> Ring, double Radius,
    bool ReverseRing = false);

/// <summary>The geometry appended by a portable pipe junction.</summary>
/// <param name="AddedControls">New controls in append order.</param>
/// <param name="AddedFaces">New quads with indices in the complete cage.</param>
public sealed record FormPipeJunctionPatchRecord(ImmutableArray<Coordinate3> AddedControls,
    ImmutableArray<FormCageQuadRecord> AddedFaces);
