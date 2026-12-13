// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the retained-rail and corner updates in fillet_executive/topology_changes.rs,
// fillet_executive/session/insertion.rs, fillet_corner/p2.rs and fillet_geom/p6.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The original pseudo-edge, its current support face and the other faces visited during its split update.</summary>
public sealed record BrepSplitRailSupport(BrepEdgeId Rail, BrepFaceId Support, ImmutableArray<BrepFaceId> OtherFaces);

/// <summary>The updated support face of a retained corner vertex in the supplied pseudo-body.</summary>
public readonly record struct BrepSplitCornerSupport(BrepVertexId Vertex, BrepFaceId Support);

/// <summary>The split target and its live support assignments, in the supplied rail and corner order.</summary>
public sealed record BrepBlendSupportSplit(Brep Target, Brep PseudoBody, ImmutableArray<BrepFaceId> Descendants,
    ImmutableArray<BrepSplitRailSupport> Rails, ImmutableArray<BrepSplitCornerSupport> Corners);

public sealed partial class Brep
{
    /// <summary>Splits one planar blend support and reassigns its retained pseudo-edges and corner vertices
    /// to the trimmed faces that contain their geometry. A contact on a shared trim keeps the original support.</summary>
    /// <remarks>The supplied rails and corners must belong to the given pseudo-body, with their contacts in the
    /// support plane. Each rail tries its midpoint, then the ends when neither face contains the previous sample.</remarks>
    public BrepBlendSupportSplit? SplitBlendSupport(BrepFaceId face, ISurface3d tool, Bounds2d toolDomain,
        Brep pseudoBody, ReadOnlySpan<BrepEdgeId> rails, ReadOnlySpan<BrepVertexId> corners,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(pseudoBody);
        ArgumentNullException.ThrowIfNull(tool);
        cancellationToken.ThrowIfCancellationRequested();
        var source = RequireFaceForQuery(face);
        var plane = ReadJoinPlane(source) ?? throw new NotSupportedException("Split rail reassignment requires an affine planar support.");
        var tolerance = source.Tolerance;
        foreach (var id in rails)
            pseudoBody.RequireEdgeForQuery(id);
        foreach (var vertex in corners)
            if ((uint)vertex.Index >= (uint)pseudoBody.Vertices.Length)
                throw new ArgumentOutOfRangeException(nameof(corners));

        var split = SplitFacesCore([face], [(tool, toolDomain)], out var groups, cancellationToken);
        if (split is not { } edited)
            return null;
        var descendants = groups[0];
        // Both children share the original affine plane. Its perpendicular drop has the same gap on each
        // support, so a drop in just one trimmed UV domain decides before any tolerant boundary test.
        var domains = descendants.ToDictionary(id => id, id => new FaceUvRegion(edited.Body,
            edited.Body.GetFace(id), cancellationToken: cancellationToken).Domain);
        var railResults = ImmutableArray.CreateBuilder<BrepSplitRailSupport>(rails.Length);
        foreach (var id in rails)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = pseudoBody.GetEdge(id);
            var owner = face;
            var others = ImmutableArray.CreateBuilder<BrepFaceId>();
            foreach (var candidate in descendants.Skip(1))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (owner != face) break;
                var membership = Classify(edge.Curve.Evaluate(edge.Interval.Midpoint), candidate);
                if (membership == 0)
                    membership = Classify(edge.Curve.Evaluate(edge.Interval.Min), candidate);
                if (membership == 0)
                    membership = Classify(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left), candidate);
                if (membership == 2)
                {
                    others.Add(face);
                    owner = candidate;
                }
                else
                    others.Add(candidate);
            }
            railResults.Add(new(id, owner, others.ToImmutable()));
        }

        var cornerResults = ImmutableArray.CreateBuilder<BrepSplitCornerSupport>(corners.Length);
        foreach (var vertex in corners)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = pseudoBody.GetVertex(vertex).Point;
            var owner = face;
            foreach (var candidate in descendants.Skip(1))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (Classify(point, candidate) == 2)
                {
                    owner = candidate;
                    break;
                }
            }
            cornerResults.Add(new(vertex, owner));
        }

        return new(edited.Body, pseudoBody, [.. descendants], railResults.MoveToImmutable(), cornerResults.MoveToImmutable());

        int Classify(Point3d point, BrepFaceId candidate)
        {
            if (!point.IsFinite || Math.Abs(plane.Normal.Dot(point.OffsetFrom(plane.Origin))) > tolerance)
                throw new NotSupportedException("A retained contact is outside its planar support tolerance.");
            var uv = plane.GetParameters(point);
            var inOriginal = domains[face].Contains(uv);
            var inChild = domains[candidate].Contains(uv);
            if (inOriginal != inChild)
                return inOriginal ? 1 : 2;
            var original = edited.Body.ClassifyFaceUv(face, uv, tolerance).Location != BrepFacePointLocation.Outside;
            var child = edited.Body.ClassifyFaceUv(candidate, uv, tolerance).Location != BrepFacePointLocation.Outside;
            return (original ? 1 : 0) + (child ? 2 : 0);
        }
    }
}
