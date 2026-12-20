// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts collapsed edge welding in solidcore-cadir/src/lib.rs.

using System.Collections.Immutable;
using System.Runtime.CompilerServices;
using System.Text.Json;
using TedToolkit.Geometry.Record.CadIr;
using static TedToolkit.Geometry.Convert.CoordinateConversion;
using static TedToolkit.Geometry.Record.CadIr.CadIrGeometryModel;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private sealed partial class RegionAssembly
    {
        private static readonly ConditionalWeakTable<CadIrGeometryModel, ImportShellMembership> ShellMemberships = new();
        private readonly Dictionary<string, string> _joinedVertices = new(StringComparer.Ordinal);
        private readonly HashSet<string> _collapsedEdges = new(StringComparer.Ordinal);

        private sealed record RegionShellMembership(List<string>[] FaceIdsByShell, ImmutableArray<CadIrOmittedShellMember> Omissions);

        private sealed class ImportShellMembership
        {
            internal readonly Dictionary<string, RegionShellMembership> Regions = new(StringComparer.Ordinal);

            // Invalid regions cannot cache their member arrays. Keep that repeatable work within the
            // existing document traversal ceiling without using the face slots needed by geometry.
            internal int RemainingOmissionVisits = MaximumFileFaces;
        }

        private (List<string>[] FaceIdsByShell, ImmutableArray<CadIrOmittedShellMember> Omissions) PrepareRegion(
            JsonElement[] shells, string regionId, ref int remaining)
        {
            const int maximumFaceLoops = 10_000;
            var visitedFaces = new HashSet<string>(StringComparer.Ordinal);
            var visitedLoops = new HashSet<string>(StringComparer.Ordinal);
            var includedFaces = new List<(string Id, string[] Loops)>();
            // Each immutable model belongs to one import, including that import's face recovery retries.
            var memberships = ShellMemberships.GetValue(model, static _ => new());
            memberships.Regions.TryGetValue(regionId, out var cached);
            var faceIdsByShell = cached?.FaceIdsByShell ?? new List<string>[shells.Length];
            var omissions = cached is null ? ImmutableArray.CreateBuilder<CadIrOmittedShellMember>() : null;
            var declaredTolerance = 0d;
            for (var index = 0; index < shells.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var shellId = ReadText(shells[index]);
                if (omissions is not null)
                {
                    faceIdsByShell[index] = ReadFaceMembers(shellId, regionId, MaximumFaces - visitedFaces.Count, omissions,
                        memberships, ref remaining);
                }
                else
                {
                    // Reuse validated IDs and notes while charging this reference's face visits again.
                    var count = faceIdsByShell[index].Count;
                    var charged = Math.Min(count, remaining);
                    remaining -= charged;
                    if (charged < count)
                        throw new JsonException($"The CADIR file exceeds its {MaximumFileFaces} face import budget.");
                }
                foreach (var faceId in faceIdsByShell[index])
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!visitedFaces.Add(faceId))
                        throw new JsonException($"The CADIR region repeats face '{faceId}'.");
                    var face = model.Find("faces", faceId);
                    CheckOwner(face, "shell", shellId);
                    declaredTolerance = Math.Max(declaredTolerance, ReadOptionalTolerance(face));
                    var loops = ReadLoopIds(model, face, faceId, out _);
                    if (loops.Length > maximumFaceLoops)
                        throw new JsonException($"CADIR face '{faceId}' has too many loops.");
                    foreach (var loopId in loops)
                        if (!visitedLoops.Add(loopId))
                            throw new JsonException($"The CADIR region repeats loop '{loopId}'.");
                    if (recovery?.Omits(faceId) != true)
                        includedFaces.Add((faceId, loops));
                }
            }
            var omittedMembers = cached?.Omissions ?? omissions!.ToImmutable();
            if (cached is null)
                memberships.Regions.Add(regionId, new(faceIdsByShell, omittedMembers));

            _regionTolerance = declaredTolerance > 0 ? Math.Clamp(declaredTolerance, 1e-7, 1) : model.Tolerance;
            var visitedEdges = new HashSet<string>(StringComparer.Ordinal);
            foreach (var (face, loops) in includedFaces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                try
                {
                    foreach (var loop in loops)
                        JoinCollapsedEdges(loop, visitedEdges);
                }
                catch (Exception error) when (recovery is not null && IsGeometryFailure(error))
                {
                    throw new FaceReadException(face, error);
                }
            }
            return (faceIdsByShell, omittedMembers);
        }

        private List<string> ReadFaceMembers(string shellId, string regionId, int availableFaces,
            ImmutableArray<CadIrOmittedShellMember>.Builder omissions, ImportShellMembership memberships, ref int remaining)
        {
            const int maximumOmittedMembers = 500_000;
            var shell = model.Find("shells", shellId);
            CheckOwner(shell, "region", regionId);
            if (model.HasUnstatedChildren(shell))
                throw new NotSupportedException($"CADIR shell '{shellId}' has unstated members.");

            var members = Get(shell, "members");
            if (members.ValueKind != JsonValueKind.Array)
                throw new JsonException("The CADIR 'members' member must be an array.");
            var inverseFaces = model.ReadShellFaces(shellId);
            if (inverseFaces.Count > availableFaces)
                throw new JsonException("The CADIR region has too many faces.");
            if (members.GetArrayLength() > availableFaces + maximumOmittedMembers - omissions.Count - inverseFaces.Count)
                throw new JsonException("The CADIR region has too many shell members.");

            var faceIds = new List<string>(inverseFaces.Count);
            foreach (var faceId in inverseFaces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                ChargeFaceVisit(ref remaining);
                faceIds.Add(faceId);
            }
            foreach (var member in members.EnumerateArray())
            {
                cancellationToken.ThrowIfCancellationRequested();
                var kind = ReadText(member, "kind");
                if (kind == "face")
                {
                    if (model.UsesInverseOwnership)
                        throw new JsonException($"CADIR 11 shell '{shellId}' must derive its faces from face owners.");
                    if (faceIds.Count == availableFaces)
                        throw new JsonException("The CADIR region has too many faces.");
                    // Visiting a face consumes a slot even if this or a later member contains an invalid ID.
                    ChargeFaceVisit(ref remaining);
                    faceIds.Add(ReadText(member, "id"));
                    continue;
                }

                var omittedKind = kind switch
                {
                    "wire_edge" => CadIrOmittedShellMemberKind.WireEdge,
                    "free_vertex" => CadIrOmittedShellMemberKind.FreeVertex,
                    _ => throw new NotSupportedException($"The CADIR shell member kind '{kind}' is unsupported."),
                };
                if (omissions.Count == maximumOmittedMembers)
                    throw new JsonException("The CADIR region has too many wire edges and free vertices in its shells.");
                if (memberships.RemainingOmissionVisits == 0)
                    throw new JsonException($"The CADIR file exceeds its {MaximumFileFaces} omitted shell member scan budget.");
                memberships.RemainingOmissionVisits--;
                // SolidCore counts these members without resolving their referenced geometry.
                omissions.Add(new(shellId, ReadText(member, "id"), omittedKind));
            }
            if (faceIds.Count == 0)
                throw new JsonException("The CADIR geometry shell has no face members.");
            return faceIds;
        }

        private static void ChargeFaceVisit(ref int remaining)
        {
            if (remaining == 0)
                throw new JsonException($"The CADIR file exceeds its {MaximumFileFaces} face import budget.");
            remaining--;
        }

        private void JoinCollapsedEdges(string loopId, HashSet<string> visitedEdges)
        {
            var boundary = ReadObject(model.Find("loops", loopId), "boundary");
            if (ReadText(boundary, "kind") != "ring")
                return;
            var coedges = ReadArray(boundary, "coedges");
            if (coedges.Length > SurfaceParameterCurves.MaximumBoundaryUses)
                throw new JsonException($"CADIR loop '{loopId}' has too many sides.");
            foreach (var reference in coedges)
            {
                var edgeId = ReadText(model.Find("coedges", ReadText(reference)), "edge");
                if (!visitedEdges.Add(edgeId))
                    continue;
                var edge = model.Find("edges", edgeId);
                if (HasCollapsedCarrier(edge))
                {
                    _collapsedEdges.Add(edgeId);
                    JoinEndpointVertices(edge);
                }
            }
        }

        private bool HasCollapsedCarrier(JsonElement edge)
        {
            var carrier = ReadObject(edge, "carrier");
            return !carrier.TryGetProperty("curve", out var curve) ||
                IsDegenerate(model.ReadCarrierGeometry(model.Find("curves", ReadText(curve))));
        }

        private void JoinEndpointVertices(JsonElement edge)
        {
            var (start, end) = model.ReadEdgeEnds(edge);
            var first = FindJoinedVertex(start);
            var last = FindJoinedVertex(end);
            if (first == last)
                return;
            if (ReadPoint(first).OffsetFrom(ReadPoint(last)).Length <= _regionTolerance)
                _joinedVertices.Add(last, first);
        }

        private Point3d ReadPoint(string vertex)
        {
            var point = ReadText(model.Find("vertices", vertex), "point");
            return Read(ReadCoordinate(model.Find("points", point), "position"));
        }

        private string FindJoinedVertex(string vertex)
        {
            var root = vertex;
            while (_joinedVertices.TryGetValue(root, out var parent))
                root = parent;
            while (_joinedVertices.TryGetValue(vertex, out var next))
            {
                _joinedVertices[vertex] = root;
                vertex = next;
            }
            return root;
        }

        private static bool IsDegenerate(JsonElement geometry)
        {
            for (var depth = 0; depth <= MaximumPlacements; depth++)
            {
                switch (ReadText(geometry, "kind"))
                {
                    case "degenerate":
                        return true;
                    case "transformed":
                        geometry = ReadObject(geometry, "basis");
                        break;
                    case "procedural" when geometry.TryGetProperty("cache", out var cache) && cache.ValueKind == JsonValueKind.Object:
                        geometry = cache;
                        break;
                    default:
                        return false;
                }
            }
            throw new NotSupportedException("The CADIR carrier exceeds the maximum placement depth.");
        }

        internal static string[] ReadLoopIds(CadIrGeometryModel model, JsonElement face, string id, out string classification)
        {
            var bounds = ReadObject(face, "loops");
            classification = ReadText(bounds, model.UsesInverseOwnership ? "kind" : "classification");
            return classification switch
            {
                "classified" => [ReadText(bounds, "outer"), .. ReadArray(bounds, "inner").Select(ReadText)],
                "unspecified" => [.. ReadArray(bounds, "loops").Select(ReadText)],
                _ => throw new JsonException($"CADIR face '{id}' has an invalid boundary classification."),
            };
        }
    }
}
