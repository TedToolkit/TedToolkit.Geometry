// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts without_named_faces in solidcore-cadir/src/lib.rs.

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Record.CadIr;
using static TedToolkit.Geometry.Record.CadIr.CadIrGeometryModel;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private static CadIrImportedRegion ReadRegionRecoveringFaces(CadIrGeometryModel model, Lazy<double> placementExtent, string body, string region,
        string kind, CancellationToken cancellationToken, ref int remaining)
    {
        const int maximumRetries = 8;
        var recovery = new RegionRecovery(model);
        FaceReadException? first = null;
        while (true)
        {
            try
            {
                var imported = new RegionAssembly(model, placementExtent, cancellationToken, recovery).ReadRegion(body, region, kind, ref remaining);
                return imported with { OmittedFaces = recovery.Omissions.ToImmutable() };
            }
            catch (FaceReadException error)
            {
                first ??= error;
                if (recovery.Omissions.Count == maximumRetries || !recovery.TryOmit(error))
                    throw new JsonException(first.Message, first.InnerException);
            }
            catch (Exception error) when (first is not null && IsGeometryFailure(error))
            {
                throw new JsonException(first.Message, first.InnerException);
            }
        }
    }

    private sealed class FaceReadException(string faceId, Exception error) : Exception(error.Message, error)
    {
        internal string FaceId { get; } = faceId;
    }

    private sealed class RegionRecovery(CadIrGeometryModel model)
    {
        private readonly HashSet<string> _faces = new(StringComparer.Ordinal);
        private readonly HashSet<string> _loops = new(StringComparer.Ordinal);
        private readonly HashSet<string> _coedges = new(StringComparer.Ordinal);

        internal ImmutableArray<CadIrOmittedFace>.Builder Omissions { get; } = ImmutableArray.CreateBuilder<CadIrOmittedFace>();
        internal bool HasOmissions => _faces.Count > 0;
        internal bool Omits(string face) => _faces.Contains(face);

        internal bool TryOmit(FaceReadException error)
        {
            if (!_faces.Add(error.FaceId))
                return false;
            Omissions.Add(new(error.FaceId, error.Message));
            var face = model.Find("faces", error.FaceId);
            foreach (var id in RegionAssembly.ReadLoopIds(face, error.FaceId, out _))
            {
                _loops.Add(id);
                if (!model.TryFind("loops", id, out var loop) || !loop.TryGetProperty("boundary", out var boundary) ||
                    boundary.ValueKind != JsonValueKind.Object || !boundary.TryGetProperty("coedges", out var coedges) ||
                    coedges.ValueKind != JsonValueKind.Array)
                    continue;
                foreach (var coedge in coedges.EnumerateArray())
                    if (coedge.ValueKind == JsonValueKind.String && coedge.GetString() is { } use)
                        _coedges.Add(use);
            }
            return true;
        }

        internal bool LeavesBoundary(string edge, string boundary, string next)
        {
            if (!model.TryFind("coedges", next, out var removed))
                return _coedges.Contains(next);
            return _loops.Contains(ReadText(removed, "owner_loop")) && ReadText(removed, "edge") == edge &&
                ReadText(removed, "radial_next") == boundary;
        }
    }

    private sealed partial class RegionAssembly
    {
        private bool WereShellsClosedBeforeRecovery(List<string>[] faceIdsByShell, bool[] closed, RegionRecovery omissions,
            HashSet<string> twins)
        {
            var retainedShell = 0;
            foreach (var faces in faceIdsByShell)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var retainedFaces = faces.Count(face => !omissions.Omits(face));
                var retainedShellIsClosed = retainedFaces > 0 && closed[retainedShell++];
                // The converted topology suffices for an unaffected shell. On a damaged shell,
                // the source rings can still establish closure before a failed face was removed.
                if (retainedFaces == faces.Count ? !retainedShellIsClosed : !HasClosedAuthoredRings(faces, twins))
                    return false;
            }
            return true;
        }

        private bool HasClosedAuthoredRings(List<string> faceIds, HashSet<string> twins)
        {
            var pairs = new Dictionary<string, (string Id, string Next, bool Reversed, bool Paired)>(StringComparer.Ordinal);
            Dictionary<int, AuthoredTwinUse>? splitPairs = null;
            try
            {
                foreach (var faceId in faceIds)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var face = model.Find("faces", faceId);
                    var hasSpatialUse = false;
                    foreach (var loopId in ReadLoopIds(face, faceId, out _))
                    {
                        var loop = model.Find("loops", loopId);
                        CheckOwner(loop, "face", faceId);
                        var boundary = ReadObject(loop, "boundary");
                        var kind = ReadText(boundary, "kind");
                        if (kind == "vertex")
                            continue;
                        if (kind != "ring" || Get(boundary, "coedges") is not { ValueKind: JsonValueKind.Array } ring ||
                            ring.GetArrayLength() is 0 or > SurfaceParameterCurves.MaximumBoundaryUses)
                            return false;
                        foreach (var item in ring.EnumerateArray())
                        {
                            var id = ReadText(item);
                            var coedge = model.Find("coedges", id);
                            CheckOwner(coedge, "owner_loop", loopId);
                            var edge = ReadText(coedge, "edge");
                            var reversed = Reversed(coedge);
                            var next = ReadText(coedge, "radial_next");
                            if (coedge.TryGetProperty("use_curve", out _))
                                return false;
                            if (twins.Contains(edge))
                            {
                                if (!PairTwin(edge, id, next, reversed))
                                    return false;
                            }
                            else if (pairs.TryGetValue(edge, out var other))
                            {
                                if (other.Paired || next != other.Id || id != other.Next || reversed == other.Reversed)
                                    return false;
                                pairs[edge] = (other.Id, other.Next, other.Reversed, true);
                            }
                            else
                            {
                                if (HasCollapsedCarrier(model.Find("edges", edge)))
                                    continue;
                                if (id == next)
                                    return false;
                                pairs.Add(edge, (id, next, reversed, false));
                            }
                            hasSpatialUse = true;
                        }
                    }
                    if (!hasSpatialUse)
                        return false;
                }
            }
            catch (Exception error) when (IsGeometryFailure(error))
            {
                // A missing or malformed boundary can justify omitting a face, but it supplies
                // no evidence that this was a solid region.
                return false;
            }
            return (pairs.Count != 0 || splitPairs is not null) && pairs.Values.All(use => use.Paired) &&
                (splitPairs is null || splitPairs.Values.All(use => use.Paired));

            bool PairTwin(string edge, string id, string next, bool reversed)
            {
                // Compaction left both proven source IDs at the same converted edge index.
                // Only their original singleton radial uses may contribute to source closure.
                if (id != next || _radialUses[edge].Uses is not [var retained] || retained.Id != id ||
                    _edgeIds[edge].Edge is not int compactEdge)
                    return false;
                var source = model.Find("edges", edge);
                var start = ReadText(source, "start");
                var end = ReadText(source, "end");
                var endpoints = string.CompareOrdinal(start, end) < 0 ? (start, end) : (end, start);
                var carrier = ReadObject(source, "carrier");
                var twin = new AuthoredTwinUse(edge, endpoints, ReadText(carrier, "curve"), ReadEdgeRange(carrier, edge), reversed);
                splitPairs ??= new();
                if (!splitPairs.TryGetValue(compactEdge, out var other))
                {
                    splitPairs.Add(compactEdge, twin);
                    return true;
                }
                if (other.Paired || other.Edge == twin.Edge || other.Endpoints != twin.Endpoints || other.Curve != twin.Curve ||
                    other.Range != twin.Range || other.Reversed == twin.Reversed)
                    return false;
                splitPairs[compactEdge] = other with { Paired = true };
                return true;
            }
        }

        private readonly record struct AuthoredTwinUse(string Edge, (string First, string Last) Endpoints,
            string Curve, ParameterInterval Range, bool Reversed, bool Paired = false);
    }
}
