// Adapts the positional boundary inputs in SolidCore's solidcore-ops/src/network.rs.

using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A portable curve and its bounded traversal within a boundary network chain.</summary>
/// <param name="Curve">The spatial curve definition.</param>
/// <param name="Interval">The increasing active interval on the curve.</param>
/// <param name="IsReversed">Whether the chain traverses the interval from its upper end.</param>
public readonly record struct BoundaryNetworkPieceRecord(CurveRecord Curve, TrimIntervalRecord Interval, bool IsReversed = false);

/// <summary>A portable directed edge and the bounded spline face beside it.</summary>
/// <param name="Piece">The curve and active interval in the chain direction.</param>
/// <param name="Surface">The adjacent spline support.</param>
/// <param name="Domain">The modeled part of the support chart.</param>
/// <param name="AlongFaceLoop">Whether the natural face loop follows the chain direction.</param>
public readonly record struct BoundaryNetworkFaceEdgeRecord(BoundaryNetworkPieceRecord Piece, SplineSurfaceRecord Surface,
    FaceDomainRecord Domain, bool AlongFaceLoop);

/// <summary>A portable curve source for a boundary surface network.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(BoundaryNetworkCurveRecord.Chain), "chain")]
[JsonDerivedType(typeof(BoundaryNetworkCurveRecord.EdgeChain), "edgeChain")]
[JsonDerivedType(typeof(BoundaryNetworkCurveRecord.Points), "points")]
[JsonDerivedType(typeof(BoundaryNetworkCurveRecord.Point), "point")]
[JsonDerivedType(typeof(BoundaryNetworkCurveRecord.TangentChain), "tangentChain")]
[JsonDerivedType(typeof(BoundaryNetworkCurveRecord.CurvatureChain), "curvatureChain")]
public abstract record BoundaryNetworkCurveRecord
{
    /// <summary>A directed chain of spatial curves in traversal order.</summary>
    /// <param name="Pieces">The bounded curves in chain order.</param>
    public sealed record Chain(ImmutableArray<BoundaryNetworkPieceRecord> Pieces) : BoundaryNetworkCurveRecord;

    /// <summary>Represents a positional boundary chain whose edge lengths are measured by chords.</summary>
    /// <param name="Pieces">The bounded edge curves, ordered and directed along the chain.</param>
    /// <remarks>Use the spatial curve encoded in <see cref="EdgeRecord.Curve"/> and specify the interval in that curve's units.</remarks>
    public sealed record EdgeChain(ImmutableArray<BoundaryNetworkPieceRecord> Pieces) : BoundaryNetworkCurveRecord;

    /// <summary>A spatial point list to interpolate by chord length.</summary>
    /// <param name="Coordinates">The spatial points in traversal order.</param>
    public sealed record Points(ImmutableArray<Coordinate3> Coordinates) : BoundaryNetworkCurveRecord;

    /// <summary>The point at the collapsed outer side of a boundary loft.</summary>
    /// <param name="Position">The spatial apex coordinate.</param>
    public sealed record Point(Coordinate3 Position) : BoundaryNetworkCurveRecord;

    /// <summary>A chain with a tangent condition against the face beside each edge.</summary>
    /// <param name="Sides">The edge and face pairs in chain order.</param>
    /// <param name="Strength">The cross-boundary tangent scale from 0.1 to 3.</param>
    public sealed record TangentChain(ImmutableArray<BoundaryNetworkFaceEdgeRecord> Sides, double Strength = 1) : BoundaryNetworkCurveRecord;

    /// <summary>A chain that constrains the loft's tangent plane and normal curvature against the adjacent faces.</summary>
    /// <param name="Sides">The edge and face pairs in chain order.</param>
    /// <param name="Strength">The cross-boundary tangent scale from 0.1 to 3.</param>
    public sealed record CurvatureChain(ImmutableArray<BoundaryNetworkFaceEdgeRecord> Sides, double Strength = 1) : BoundaryNetworkCurveRecord;
}
