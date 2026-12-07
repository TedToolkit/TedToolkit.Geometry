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
    private static CadIrImportedRegion ReadRegionRecoveringFaces(CadIrGeometryModel model, string body, string region,
        string kind, CancellationToken cancellationToken, ref int remaining)
    {
        const int maximumRetries = 8;
        var recovery = new RegionRecovery(model);
        FaceReadException? first = null;
        while (true)
        {
            try
            {
                var imported = new RegionAssembly(model, cancellationToken, recovery).ReadRegion(body, region, kind, ref remaining);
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
}
