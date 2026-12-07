// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sheet_regions and canonical loop ordering in SolidCore's prism/sheet.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A planar sheet's regions and whether distinct faces share a topological vertex.</summary>
/// <param name="Regions">The counterclockwise outers and their clockwise holes, in canonical order.</param>
/// <param name="Touching">Whether two faces share a vertex in the input body.</param>
public sealed record PlanarSheetProfiles(ImmutableArray<PlanarProfileRegion> Regions, bool Touching);

public sealed partial class Brep
{
    /// <summary>Reads the spatial boundary curves of every planar face as directed profiles in the given frame.</summary>
    /// <param name="frame">The frame on which to express the regions. Faces may be offset along its normal.</param>
    /// <param name="tolerance">The positive reading distance in model units, increased by each edge's own tolerance when needed.</param>
    /// <param name="cancellationToken">Cancels the face and edge traversal.</param>
    /// <returns>The regions with holes and shared-vertex information.</returns>
    /// <remarks>A loop starts at its smallest segment start, ordered by grid-rounded X and Y and then by
    /// exact coordinates. Regions and holes have the same order, with larger loop areas first at equal starts.</remarks>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The face support, edge, or loop cannot be read within the supported bounds.</exception>
    /// <exception cref="OperationCanceledException">The traversal was canceled.</exception>
    public PlanarSheetProfiles ReadPlanarSheetProfiles(Frame3d frame, double tolerance = 1e-7,
        CancellationToken cancellationToken = default) =>
        ReadPlanarSheetProfiles(frame, tolerance, selected: null, cancellationToken);

    private PlanarSheetProfiles ReadPlanarSheetProfiles(Frame3d frame, double tolerance, IReadOnlySet<int>? selected,
        CancellationToken cancellationToken)
    {
        if (!frame.IsValid() || !frame.Origin.IsFinite)
            throw new ArgumentException("The profile frame must be finite and orthonormal.", nameof(frame));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();

        var reader = new PlanarProfileEdgeReader(frame, Tolerance);
        var owners = new Dictionary<BrepVertexId, int>();
        var regions = new List<PlanarProfileRegion>();
        var touching = false;
        for (var faceIndex = 0; faceIndex < Faces.Length; faceIndex++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (selected is not null && !selected.Contains(faceIndex))
                continue;
            var face = Faces[faceIndex];
            var facing = GetPlanarNormal(face).Dot(frame.ZAxis);
            if (!(Math.Abs(facing) >= 1 - 1e-9))
                throw new NotSupportedException("A sheet face is not parallel to the profile frame.");
            var pieces = new List<PlanarProfileLoop>();
            foreach (var loopId in face.Loops)
            {
                var segments = new List<(BrepVertexId? Vertex, PlanarProfileSegment Segment)>();
                foreach (var use in GetLoop(loopId).Edges)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var edge = GetEdge(use.Edge);
                    if (edge.StartVertex is not { } v0 || edge.EndVertex is not { } v1)
                        throw new NotSupportedException("A sheet edge is missing a topological vertex.");
                    var start = use.IsReversed ? v1 : v0;
                    var end = use.IsReversed ? v0 : v1;
                    var read = reader.Read(edge, use.IsReversed, GetVertex(start).Point, GetVertex(end).Point,
                        Math.Max(tolerance, edge.Tolerance));
                    for (var i = 0; i < read.Length; i++)
                        segments.Add((i == 0 ? start : null, read[i]));
                    touching |= SharesVertex(v0, faceIndex);
                    touching |= SharesVertex(v1, faceIndex);
                }
                if (segments.Count == 0)
                    throw new NotSupportedException("A sheet loop has no spatial boundary edges.");
                foreach (var piece in SplitSheetLoop([.. segments]))
                    pieces.Add(facing > 0 ? piece : piece.Reverse());
            }
            try
            {
                regions.AddRange(PlanarProfileRegion.GroupOrientedLoops([.. pieces], requireDecidedContainment: true));
            }
            catch (ArgumentException exception)
            {
                throw new NotSupportedException("The orientation or containment of a sheet loop is unresolved.", exception);
            }
        }

        return new(OrderPlanarProfiles(regions, tolerance), touching);

        bool SharesVertex(BrepVertexId vertex, int faceIndex) =>
            !owners.TryAdd(vertex, faceIndex) && owners[vertex] != faceIndex;
    }

    internal static ImmutableArray<PlanarProfileRegion> OrderPlanarProfiles(IEnumerable<PlanarProfileRegion> regions,
        double tolerance, Action<PlanarProfileSegment, PlanarProfileSegment>? onRebase = null) =>
        [.. regions
            .Select(region =>
            {
                var (outer, key) = CanonicalProfileLoop(region.Outer, tolerance, onRebase);
                var holes = region.Holes.Select(hole => CanonicalProfileLoop(hole, tolerance, onRebase))
                    .OrderBy(pair => pair.Key).Select(pair => pair.Loop);
                return (Region: new PlanarProfileRegion(outer, [.. holes]), Key: key);
            })
            .OrderBy(pair => pair.Key).Select(pair => pair.Region)];

    private static Vector3d GetPlanarNormal(BrepFace face)
    {
        if (face.Plane is { } plane && plane.AxisU.TryNormalizeDirection(out var u) &&
            plane.AxisV.TryNormalizeDirection(out var v) && u.Cross(v).TryUnitize(out var normal))
            return normal;
        if (AffineSurfaceChart.TryCreate(face.Surface, out var chart))
            return chart.Frame.ZAxis;
        throw new NotSupportedException("A sheet face has no planar support.");
    }

    private static IEnumerable<PlanarProfileLoop> SplitSheetLoop((BrepVertexId? Vertex, PlanarProfileSegment Segment)[] segments)
    {
        var pending = new Stack<(BrepVertexId? Vertex, PlanarProfileSegment Segment)[]>();
        pending.Push(segments);
        while (pending.TryPop(out var piece))
        {
            var first = piece.Length;
            var last = -1;
            var seen = new Dictionary<BrepVertexId, int>();
            for (var i = 0; i < piece.Length; i++)
            {
                if (piece[i].Vertex is not { } vertex || seen.TryAdd(vertex, i) || seen[vertex] >= first)
                    continue;
                first = seen[vertex];
                last = i;
            }
            if (last < 0)
                yield return new([.. piece.Select(pair => pair.Segment)]);
            else
            {
                pending.Push(piece[first..last]);
                pending.Push([.. piece[last..], .. piece[..first]]);
            }
        }
    }

    private static (PlanarProfileLoop Loop, ProfileSortKey Key) CanonicalProfileLoop(PlanarProfileLoop loop, double tolerance,
        Action<PlanarProfileSegment, PlanarProfileSegment>? onRebase)
    {
        var segments = loop.Segments.Select(segment =>
        {
            if (segment is not ProfileArc arc)
                return segment;
            var rebased = arc with { StartAngleRadians = PlanarProfileEdgeReader.PrincipalAngle(arc.StartAngleRadians) };
            onRebase?.Invoke(arc, rebased);
            return rebased;
        }).ToArray();
        var start = 0;
        var key = KeyAt(0);
        for (var i = 1; i < segments.Length; i++)
        {
            var candidate = KeyAt(i);
            if (candidate.CompareTo(key) >= 0)
                continue;
            start = i;
            key = candidate;
        }
        var rotated = new PlanarProfileLoop([.. segments.AsSpan(start), .. segments.AsSpan(0, start)]);
        return (rotated, key with { NegativeArea = -Math.Abs(rotated.GetSignedArea().Value) });

        ProfileSortKey KeyAt(int index)
        {
            var p = segments[index].Start;
            return new(Math.Round(p.X / tolerance, MidpointRounding.AwayFromZero) + 0d,
                Math.Round(p.Y / tolerance, MidpointRounding.AwayFromZero) + 0d, p.X, p.Y, 0);
        }
    }

    private readonly record struct ProfileSortKey(double GridX, double GridY, double X, double Y, double NegativeArea)
        : IComparable<ProfileSortKey>
    {
        public int CompareTo(ProfileSortKey other)
        {
            var order = GridX.CompareTo(other.GridX);
            if (order == 0)
                order = GridY.CompareTo(other.GridY);
            if (order == 0)
                order = CompareCoordinate(X, other.X);
            if (order == 0)
                order = CompareCoordinate(Y, other.Y);
            return order == 0 ? NegativeArea.CompareTo(other.NegativeArea) : order;
        }

        private static int CompareCoordinate(double a, double b) => a == 0 && b == 0
            ? BitConverter.DoubleToInt64Bits(a).CompareTo(BitConverter.DoubleToInt64Bits(b))
            : a.CompareTo(b);
    }
}
