// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts separate_ends/selection.rs::plan and SeparateEndGroups::build for two cardinal pairs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record IndependentPostFootPair(PostFootSeparateEnds Geometry, PostFootEndCorridor Corridor,
        PostFootArm First, PostFootArm Second);

    internal bool TryAssembleIndependentPostFootEnds(ReadOnlySpan<BrepEdgeRound> rounds, BrepBlendRunOutKind kind,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId[] added)
    {
        result = null;
        added = [];
        token.ThrowIfCancellationRequested();
        if (rounds.Length != 4 || kind is not (BrepBlendRunOutKind.Round or BrepBlendRunOutKind.Chamfer) ||
            !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        var size = rounds[0].Radius;
        if (!(size > tolerance && double.IsFinite(size)))
            return false;

        try
        {
            if (!TryGroupIndependentPostFootPicks(rounds, size, token, out var groups) ||
                !TryReadIndependentPostFootPair(groups[0], tolerance, token, out var first) ||
                !TryReadIndependentPostFootPair(groups[1], tolerance, token, out var second))
                return false;
            var padding = Math.Max(tolerance, Tolerance);
            if (!Separates(first.First, second.First, padding) || !Separates(first.First, second.Second, padding) ||
                !Separates(first.Second, second.First, padding) || !Separates(first.Second, second.Second, padding) ||
                !TryCloseIndependentPostFootPair(first.Geometry, first.Corridor, kind, size, tolerance, token, out var staged, out var firstFaces) ||
                firstFaces is not [_, _])
                return false;

            // The first pass must leave each unprocessed guide as exactly its original edge.
            var pending = groups[1];
            if (!IsHeldPostFootGuide(GetEdge(pending[0].Edge), staged.GetEdge(pending[0].Edge)) ||
                !IsHeldPostFootGuide(GetEdge(pending[1].Edge), staged.GetEdge(pending[1].Edge)) ||
                !staged.TryPreparePostFootSeparateEnds(pending[0], pending[1], tolerance, token, out var geometry))
                return false;
            IReadOnlyDictionary<BrepFaceId, PostFootRetainedCap>? retainedCaps = null;
            if (kind == BrepBlendRunOutKind.Round && !TryReadFirstPostFootCaps(staged, first, firstFaces, token, out retainedCaps))
                return false;
            if (!staged.TryCertifyPostFootEndCorridorWithRetainedCaps(geometry, tolerance, token, retainedCaps, out var corridor) ||
                !staged.TryCloseIndependentPostFootPair(geometry, corridor, kind, size, tolerance, token, out var finished, out var secondFaces) ||
                secondFaces is not [_, _])
                return false;
            token.ThrowIfCancellationRequested();
            result = finished;
            added = [.. firstFaces, .. secondFaces];
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or
                                      KeyNotFoundException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool IsHeldPostFootGuide(BrepEdge original, BrepEdge held) =>
        ReferenceEquals(original.Curve, held.Curve) && original.Interval == held.Interval &&
        original.StartVertex == held.StartVertex && original.EndVertex == held.EndVertex &&
        original.Tolerance == held.Tolerance && original.RayTraversalIsReversed == held.RayTraversalIsReversed &&
        ReferenceEquals(original.CurveLabel, held.CurveLabel) && original.MassAttribute == held.MassAttribute &&
        original.IsNativeBareLine == held.IsNativeBareLine && original.NativeLineBasis == held.NativeLineBasis;

    private bool TryGroupIndependentPostFootPicks(ReadOnlySpan<BrepEdgeRound> rounds, double size, CancellationToken token,
        out BrepEdgeRound[][] groups)
    {
        groups = [];
        var ordered = rounds.ToArray();
        Array.Sort(ordered, static (a, b) => a.Edge.Index.CompareTo(b.Edge.Index));
        var endpoints = new Dictionary<BrepVertexId, List<BrepEdgeRound>>();
        for (var i = 0; i < ordered.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var round = ordered[i];
            if (round.Radius != size || (uint)round.Edge.Index >= (uint)_edges.Length ||
                i > 0 && ordered[i - 1].Edge == round.Edge ||
                GetEdge(round.Edge) is not { StartVertex: { } a, EndVertex: { } b } || a == b ||
                !Add(a, round) || !Add(b, round))
                return false;
        }
        // Native plans visit shared vertices in body order, then the two original edge slots.
        groups = endpoints.Where(pair => pair.Value.Count == 2).OrderBy(pair => pair.Key.Index)
            .Select(pair => pair.Value.ToArray()).ToArray();
        return groups.Length == 2 && groups.SelectMany(pair => pair).Select(round => round.Edge).ToHashSet().Count == 4;

        bool Add(BrepVertexId at, BrepEdgeRound round)
        {
            if (!endpoints.TryGetValue(at, out var uses))
                endpoints.Add(at, uses = new(2));
            if (uses.Count == 2)
                return false;
            uses.Add(round);
            return true;
        }
    }

    private bool TryReadIndependentPostFootPair(BrepEdgeRound[] pair, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out IndependentPostFootPair? result)
    {
        result = null;
        if (!TryPreparePostFootSeparateEnds(pair[0], pair[1], tolerance, token, out var geometry) ||
            !TryCertifyPostFootEndCorridor(geometry, tolerance, token, out var corridor))
            return false;
        var corner = GetVertex(geometry.Corner).Point;
        if (!TryReadPostFootArm(geometry.First, geometry.Second.Wall, geometry.Corner, corner, tolerance, token, out var a) ||
            !TryReadPostFootArm(geometry.Second, geometry.First.Wall, geometry.Corner, corner, tolerance, token, out var b))
            return false;
        result = new(geometry, corridor, a, b);
        return true;
    }

    private bool TryCloseIndependentPostFootPair(PostFootSeparateEnds geometry, PostFootEndCorridor corridor,
        BrepBlendRunOutKind kind, double size, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId[] added) =>
        kind == BrepBlendRunOutKind.Round
            ? TryClosePostFootSeparateEnds(geometry, corridor, tolerance, token, out result, out added)
            : TryClosePostFootChamfers(geometry, corridor, size, tolerance, token, out result, out added, placed: false);

    private bool TryReadFirstPostFootCaps(Brep staged, IndependentPostFootPair source, BrepFaceId[] faces, CancellationToken token,
        [NotNullWhen(true)] out IReadOnlyDictionary<BrepFaceId, PostFootRetainedCap>? result)
    {
        result = null;
        var caps = new Dictionary<BrepFaceId, PostFootRetainedCap>();
        if (!AddArm(source.Geometry.First, source.Corridor.First, faces[0]) ||
            !AddArm(source.Geometry.Second, source.Corridor.Second, faces[1]))
            return false;
        result = caps;
        return true;

        bool AddArm(PostFootSeparateEnd end, PostFootFarCap far, BrepFaceId cylinder)
        {
            var appended = staged.GetFace(cylinder);
            if (cylinder.Index < _faces.Length || appended.SurfaceLabel is not CylinderFaceLabel)
                return false;
            var boundary = staged.GetFaceEdgeIds(cylinder);
            foreach (var cap in new[] { end.OpeningWall, far.Face })
            {
                token.ThrowIfCancellationRequested();
                if (GetFace(cap).Plane is not { } plane || !ReferenceEquals(staged.GetFace(cap).Plane, plane) ||
                    boundary.Intersect(staged.GetFaceEdgeIds(cap)).ToArray() is not [var rib] ||
                    !caps.TryAdd(cap, new(rib, cylinder)))
                    return false;
            }
            return true;
        }
    }

    private static bool Separates(PostFootArm first, PostFootArm second, double padding)
    {
        var allowance = new RoundedInterval(-padding, padding);
        for (var axis = 0; axis < 3; axis++)
        {
            var a = World(first, axis).TightAdd(allowance);
            var b = World(second, axis).TightAdd(allowance);
            if (a.IsFinite && b.IsFinite && (a.High < b.Low || b.High < a.Low))
                return true;
        }
        return false;

        static RoundedInterval World(PostFootArm arm, int axis)
        {
            var (direction, interval) = arm.U.Component == axis ? (arm.U, arm.Occupied.U) :
                arm.V.Component == axis ? (arm.V, arm.Occupied.V) : (arm.H, arm.Occupied.H);
            return direction.Sign > 0 ? interval : new(-interval.High, -interval.Low);
        }
    }
}
