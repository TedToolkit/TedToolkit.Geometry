// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the paired circular fillets in SolidCore gallery #1191.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundPairedTubeRimSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds.Length != 2 || body.Faces.IsDefault || body.Vertices.IsDefault || body.Loops.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (4, 6, 4, 6) ||
            body.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord) != 2 ||
            body.Faces.Any(face => !HasSupportedCircularRimMetadata(face)) ||
            !IsPairedRoundRimRecord(body.Edges[rounds[0].Edge.Index]) || !IsPairedRoundRimRecord(body.Edges[rounds[1].Edge.Index]))
            return null;

        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var reach = Math.Min(source.Tolerance, CircularRimProofReach);
        var (first, firstRadius) = rounds[0];
        var (second, secondRadius) = rounds[1];
        if (source.PlanPairedTubeRims(first, firstRadius, second, secondRadius, reach, cancellationToken) is not { } plan)
            return null;

        // Each proven radial interval is independent. Keep result face IDs in record order for either input order.
        var outer = first == plan.OuterRim ? rounds[0] : rounds[1];
        var inner = first == plan.OuterRim ? rounds[1] : rounds[0];
        if (!TryApplyPairedTubeRim(source, outer, plan.OuterWall, plan.Cap, cancellationToken, out var intermediate, out var outerFace) ||
            !TryApplyPairedTubeRim(intermediate, inner, plan.InnerWall, plan.Cap, cancellationToken, out var inserted, out var innerFace) ||
            inserted.CertifyPairedTubeBoreRail(plan.InnerWall, innerFace, reach, cancellationToken) is not { } result ||
            (result.Faces.Length, result.Edges.Length, result.Vertices.Length) != (6, 10, 6) ||
            result.GetMaterialCensus() != (1, 0) || result.GetCertifiedVolumeSign() != BrepVolumeSign.Positive ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !ReferenceEquals(source.GetFace(plan.OppositeCap), result.GetFace(plan.OppositeCap)))
            return null;

        foreach (var loop in source.GetFace(plan.OppositeCap).Loops)
        {
            if (!ReferenceEquals(source.GetLoop(loop), result.GetLoop(loop)))
                return null;
        }

        var materialShells = result.Shells.ToArray().Where(shell =>
            result.GetRegion(shell.Region) is { IsExterior: false, IsVoid: false }).ToArray();
        if (materialShells is not [var material])
            return null;
        var materialSides = new Dictionary<BrepFaceId, bool>();
        foreach (var face in material.Faces)
        {
            if (!materialSides.TryAdd(face.Face, face.IsReversed))
                return null;
        }

        for (var index = 0; index < result.Edges.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = new BrepEdgeId(index);
            var uses = result.GetRadialEdgeUses(edge);
            // Raw trim direction is relative to the natural chart. The material shell can use its other side.
            if (uses is not [var a, var b] || !materialSides.TryGetValue(a.Face, out var reverseA) ||
                !materialSides.TryGetValue(b.Face, out var reverseB) || (a.IsUpper ^ reverseA) == (b.IsUpper ^ reverseB))
                return null;
            if (index < source.Edges.Length && edge != outer.Edge && edge != inner.Edge &&
                edge != plan.OuterSeam && edge != plan.InnerSeam)
            {
                var old = source.GetEdge(edge);
                if (old != result.GetEdge(edge) || old.StartVertex is not { } vertex || old.EndVertex != vertex ||
                    source.GetVertex(vertex) != result.GetVertex(vertex) || !source.GetRadialEdgeUses(edge).SequenceEqual(uses))
                    return null;
                continue;
            }

            var ownerReach = reach;
            var spatial = result.GetEdge(edge);
            if (spatial.Tolerance > 0)
                ownerReach = Math.Min(ownerReach, spatial.Tolerance);
            foreach (var use in uses)
            {
                var faceZone = result.GetFace(use.Face).Tolerance;
                if (faceZone > 0)
                    ownerReach = Math.Min(ownerReach, faceZone);
                var loop = result.GetLoop(result.GetFace(use.Face).Loops[use.LoopIndex]);
                if (loop.GetTrim(use.TrimIndex).ParameterCurve is null)
                    return null;
            }
            if (!result.TryBoundEdgeTrimGap(edge, ownerReach, out _, cancellationToken))
                return null;
        }

        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        cancellationToken.ThrowIfCancellationRequested();
        return (record, [outerFace, innerFace]);
    }

    private static bool IsPairedRoundRimRecord(EdgeRecord edge) =>
        edge is { StartVertex: int start, EndVertex: int end, CurveLabel: null or CircleRecord, NativeCarrier: null,
            MassAttribute: null, IsRayTraversalReversed: false } && start == end;

    private static bool TryApplyPairedTubeRim(Brep body, BrepEdgeRound request, BrepFaceId wall, BrepFaceId cap,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? result, out BrepFaceId face)
    {
        cancellationToken.ThrowIfCancellationRequested();
        result = null;
        face = default;
        var selected = body.GetEdge(request.Edge);
        return selected.StartVertex is { } anchor &&
            ExactRoundBuilder.TryInsertCircularRound(body, request.Edge, request.Radius, out var inserted, out face) &&
            ReferenceEquals(body.GetFace(cap).NurbsForm, inserted.GetFace(cap).NurbsForm) &&
            TryRetainCircularRimMetadata(body, inserted, request.Edge, anchor, wall, cap, out result);
    }
}
