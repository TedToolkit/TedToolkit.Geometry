// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/stop.rs::stop_at_bodies.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The retained walls and the original wall face that supplied each surviving face.</summary>
/// <param name="Body">The retained wall sheet.</param>
/// <param name="FaceSources">Original wall face IDs in the result's face order.</param>
public sealed record BrepStopAtBodiesResult(Brep Body, ImmutableArray<BrepFaceId> FaceSources);

public sealed partial class Brep
{
    internal const int MaximumStopBodies = 10_000;
    private const int MaximumStopStarts = 100_000;
    private const double StopMaximumForwardPart = 1e-6;

    /// <summary>Stops straight swept walls at the first bounded tool faces in their way.</summary>
    /// <param name="bodies">Up to 10,000 tool bodies or sheets in imprint order.</param>
    /// <param name="starts">One to 100,000 finite points matching corners at the start of the wall chains.</param>
    /// <param name="along">The sweep direction, with finite squared length of at least 1e-24.</param>
    /// <param name="tolerance">The optional finite positive model tolerance used for imprinting.</param>
    /// <param name="cancellationToken">Cancels the imprints, side proofs, or face removal.</param>
    /// <returns>The retained walls with their face origins, or null when no tool divides a wall face.</returns>
    /// <remarks>The walls must be affine sheets with explicit straight boundaries. The tools retain their own
    /// trimmed boundaries. Every cut edge bounding a retained face must have a complete start-side proof.
    /// An inherited wall edge with unresolved cutter provenance makes the result unsupported.</remarks>
    /// <exception cref="ArgumentException">An input count, start point, or sweep direction is invalid.</exception>
    /// <exception cref="ArgumentNullException">A tool is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The imprint tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">No imprinted wall piece holds a start corner.</exception>
    /// <exception cref="NotSupportedException">A wall, imprint, or cut-edge side cannot be proved.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepStopAtBodiesResult? StopAtBodies(ReadOnlySpan<Brep> bodies, ReadOnlySpan<Point3d> starts, Vector3d along,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (bodies.Length > MaximumStopBodies)
            throw new ArgumentException("Supply at most 10,000 stopping bodies.", nameof(bodies));
        if (starts.Length is < 1 or > MaximumStopStarts)
            throw new ArgumentException("Supply between one and 100,000 start corners.", nameof(starts));
        foreach (var start in starts)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!start.IsFinite)
                throw new ArgumentException("Start corners must be finite.", nameof(starts));
        }
        var squaredLength = along.LengthSquared;
        if (!(squaredLength >= Line3d.SquaredZero && double.IsFinite(squaredLength)))
            throw new ArgumentException("The sweep direction must have finite squared length of at least 1e-24.", nameof(along));
        var direction = Math.Abs(squaredLength - 1) > Line3d.SquaredZero ? along.Divide(Math.Sqrt(squaredLength)) : along;
        if (!(Math.Abs(direction.LengthSquared - 1) <= 1e-9))
            throw new ArgumentException("The sweep direction cannot be unitized.", nameof(along));
        if (tolerance is { } zone && !(zone > 0 && double.IsFinite(zone)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (bodies.IsEmpty)
            return null;
        RequireStraightStopWalls(cancellationToken);

        var current = this;
        var sources = Enumerable.Range(0, _faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        var cuts = new bool[_edges.Length];
        var divided = false;
        var incompleteCuts = false;
        foreach (var tool in bodies)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var imprint = current.ImprintSections(tool, tolerance, cancellationToken, trackProvenance: true);
            var next = imprint.Body;
            var edits = imprint.Edits!;
            divided |= next._faces.Length != current._faces.Length;
            incompleteCuts |= imprint.OmittedSections is { Count: > 0 };
            var nextSources = new BrepFaceId[next._faces.Length];
            for (var i = 0; i < nextSources.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var original = edits.GetFaceSource(i);
                if ((uint)original >= (uint)sources.Length)
                    throw new InvalidOperationException("An imprinted face has no original wall face.");
                nextSources[i] = sources[original];
            }
            var nextCuts = new bool[next._edges.Length];
            for (var i = 0; i < nextCuts.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var original = edits.GetEdgeSource(i);
                // A new edge without a tagged ancestor was created by this imprint.
                nextCuts[i] = original >= cuts.Length || cuts[original];
            }
            // A reused stock edge may instead lie within a tool face. The imprint map alone cannot
            // say whether it coincided with an actual tool edge, which is a native cut barrier.
            foreach (var edge in imprint.Edges.Values)
                incompleteCuts |= !nextCuts[edge.Index];
            (current, sources, cuts) = (next, nextSources, nextCuts);
        }
        if (!divided)
            return null;
        if (incompleteCuts)
            throw new NotSupportedException("A tool cut lacks a complete edge or its provenance on the walls.");

        var keep = current.ReadStoppedWallFaces(cuts, starts, direction, cancellationToken);
        var removed = new List<BrepFaceId>();
        var from = ImmutableArray.CreateBuilder<BrepFaceId>();
        for (var i = 0; i < keep.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (keep[i])
                from.Add(sources[i]);
            else
                removed.Add(new(i));
        }
        var result = removed.Count == 0 ? current : current.RemoveFaces(removed.ToArray(), cancellationToken);
        return new(result, from.ToImmutable());

        void RequireStraightStopWalls(CancellationToken token)
        {
            if (IsManifoldSolid || _faces.Length == 0)
                throw new NotSupportedException("Stopping requires straight swept walls supplied as a sheet.");
            foreach (var face in _faces)
            {
                token.ThrowIfCancellationRequested();
                if (face.Loops.Length != 1 || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                    face.DraftedSurface is not null ||
                    (face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0)) is null)
                    throw new NotSupportedException("A wall must have an affine chart and one explicit outer loop.");
                var loop = GetLoop(face.Loops[0]);
                if (loop.TrimCount < 3)
                    throw new NotSupportedException("A wall must have an explicit straight boundary.");
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.Edge is not { } edge || !IsAffineBooleanEdge(GetEdge(edge).Curve))
                        throw new NotSupportedException("A wall must have an explicit straight boundary.");
                }
            }
        }
    }

    private bool[] ReadStoppedWallFaces(bool[] cuts, ReadOnlySpan<Point3d> starts, Vector3d direction,
        CancellationToken cancellationToken)
    {
        var parent = Enumerable.Range(0, _faces.Length).ToArray();
        var maximumTolerance = Tolerance;
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            maximumTolerance = Math.Max(maximumTolerance, _edges[i].Tolerance);
            if (cuts[i])
                continue;
            var uses = GetRadialEdgeUses(new(i));
            for (var j = 1; j < uses.Length; j++)
            {
                var first = Root(uses[0].Face.Index);
                var other = Root(uses[j].Face.Index);
                parent[Math.Max(first, other)] = Math.Min(first, other);
            }
        }

        var size = GetBounds(BrepBoundsMode.Tight, modelTolerance: 0).Size.Length;
        var accept = 10 * Math.Max(maximumTolerance, size * 1e-9);
        if (!double.IsFinite(accept))
            throw new NotSupportedException("The wall start matching tolerance is not finite.");
        var atStart = new bool[_vertices.Length];
        for (var i = 0; i < atStart.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var start in starts)
                if (_vertices[i].Point.OffsetFrom(start).Length <= accept)
                {
                    atStart[i] = true;
                    break;
                }
        }
        var wanted = new HashSet<int>();
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if ((edge.StartVertex is { } start && atStart[start.Index]) || (edge.EndVertex is { } end && atStart[end.Index]))
                foreach (var use in GetRadialEdgeUses(new(i)))
                    wanted.Add(Root(use.Face.Index));
        }
        if (wanted.Count == 0)
            throw new InvalidOperationException("No imprinted wall piece holds a start corner.");

        var keep = new bool[_faces.Length];
        for (var i = 0; i < keep.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            keep[i] = wanted.Contains(Root(i));
        }
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!cuts[i])
                continue;
            foreach (var use in GetRadialEdgeUses(new(i)))
            {
                if (!keep[use.Face.Index])
                    continue;
                var side = GetEdgeUseSideAlong(use, new(use.Face, false), direction, StopMaximumForwardPart, cancellationToken);
                if (side.Status == BrepEdgeUseSideAlongStatus.RunsOn)
                    throw new NotSupportedException("Part of a retained wall runs on past the side of a stopping body.");
                if (side.Status != BrepEdgeUseSideAlongStatus.Within)
                    throw new NotSupportedException("The retained wall's side is not proved along a complete cut edge.");
            }
        }
        return keep;

        int Root(int face)
        {
            while (parent[face] != face)
            {
                parent[face] = parent[parent[face]];
                face = parent[face];
            }
            return face;
        }
    }
}
