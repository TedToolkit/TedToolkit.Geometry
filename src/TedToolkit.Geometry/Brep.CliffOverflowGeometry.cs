// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fillet_overflow.rs::outward_plane, param_on, ends_of and edge_arcs,
// with the typed refusals in error/blend/cliff.rs and error/blend/overflow.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The modeled cliff input required to obtain its outward plane.</summary>
public enum CliffPlaneInput
{
    /// <summary>The face has no planar wall support.</summary>
    Plane,
    /// <summary>The face has no resolvable exterior use.</summary>
    OutwardFaceUse,
}

/// <summary>The cliff face and the missing input of its planar extension.</summary>
public readonly record struct CliffPlaneFailure(BrepFaceId Face, CliffPlaneInput Input);

/// <summary>The failed operation on the original edge while carrying a cliff extension along its boundary.</summary>
public enum CliffEdgePathFailure
{
    /// <summary>A supplied endpoint does not drop within ten tolerances of the modeled edge.</summary>
    EdgePieceEndOntoEdge,
    /// <summary>The edge has no topological vertex at its start.</summary>
    EdgeStartVertex,
    /// <summary>The edge has no topological vertex at its end.</summary>
    EdgeEndVertex,
}

public sealed partial class Brep
{
    /// <summary>Gets the supporting plane of a cliff face, with its normal pointing out of the body.</summary>
    /// <remarks>An authored plane supplies its original origin. A spline supplies its planar control-net frame.</remarks>
    public bool TryGetOutwardCliffPlane(BrepFaceId face, out Plane3d plane, out CliffPlaneFailure? failure)
    {
        var source = RequireFaceForQuery(face);
        plane = default;
        failure = null;
        Plane3d basis;
        if (source.Plane is { } authored)
            basis = new(authored.Origin, authored.Normal);
        else if (source.ProceduralBlend is not null || source.ProceduralSweep is not null)
            throw new NotSupportedException("The cliff plane requires a spline or an authored plane.");
        else if (!source.NurbsForm.IsPlanar(out basis, out _, 1e-12))
        {
            failure = new(face, CliffPlaneInput.Plane);
            return false;
        }
        var sides = LazyInitializer.EnsureInitialized(ref _outwardFaceSides, ReadOutwardSides);
        if (sides[face.Index] is not { } reversed)
        {
            failure = new(face, CliffPlaneInput.OutwardFaceUse);
            return false;
        }
        plane = reversed ? new(basis.Origin, basis.Normal.Scale(-1)) : basis;
        return true;
    }

    /// <summary>Finds the direct way between two points on a cliff extension edge and, on a closed edge,
    /// the other way through its seam vertex.</summary>
    /// <remarks>Each piece retains the source curve and increasing parameter interval. The second path
    /// lists its pieces in travel order from the first point. Pieces of negligible parameter length are omitted.
    /// A closest foot at either end must be within ten model tolerances of the point.</remarks>
    public bool TryGetCliffOverflowEdgePaths(BrepEdgeId edge, Point3d from, Point3d to,
        out ImmutableArray<ImmutableArray<SurfaceBoundaryEdge>> paths, out CliffEdgePathFailure? failure,
        double tolerance = DefaultTolerance)
    {
        var source = RequireEdgeForQuery(edge);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        paths = [];
        failure = null;
        var reach = 10 * tolerance;
        if (ClosestPointOnEdge(edge, from, 0) is not { EdgeParameter: { } a, Distance: var gapA } || gapA > reach ||
            ClosestPointOnEdge(edge, to, 0) is not { EdgeParameter: { } b, Distance: var gapB } || gapB > reach)
        {
            failure = CliffEdgePathFailure.EdgePieceEndOntoEdge;
            return false;
        }
        if (source.StartVertex is null || source.EndVertex is null)
        {
            failure = source.StartVertex is null ? CliffEdgePathFailure.EdgeStartVertex : CliffEdgePathFailure.EdgeEndVertex;
            return false;
        }
        var lo = Math.Min(a, b);
        var hi = Math.Max(a, b);
        var threshold = 1e-12 * Math.Max(1, source.Interval.Length);
        var direct = ImmutableArray.CreateBuilder<SurfaceBoundaryEdge>(1);
        Append(direct, lo, hi);
        if (source.StartVertex != source.EndVertex)
        {
            paths = [direct.ToImmutable()];
            return true;
        }
        var throughVertex = ImmutableArray.CreateBuilder<SurfaceBoundaryEdge>(2);
        if (a >= b)
        {
            Append(throughVertex, hi, source.Interval.Max);
            Append(throughVertex, source.Interval.Min, lo);
        }
        else
        {
            Append(throughVertex, source.Interval.Min, lo);
            Append(throughVertex, hi, source.Interval.Max);
        }
        paths = [direct.ToImmutable(), throughVertex.ToImmutable()];
        return true;

        void Append(ImmutableArray<SurfaceBoundaryEdge>.Builder pieces, double start, double end)
        {
            if (end - start > threshold)
                pieces.Add(new(source.Curve, new(start, end)));
        }
    }
}
