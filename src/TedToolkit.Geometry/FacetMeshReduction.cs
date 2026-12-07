// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the deterministic guarded collapse scheduler and output compaction in SolidCore's mesh_reduce.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal sealed record FacetReductionResult(FacetShellData Mesh, Vector3d[]? Normals, int OriginalTriangles,
    int RemovedDuplicateTriangles, bool IsClosed);

internal static class FacetMeshReduction
{
    private enum QueueState { Idle, Ready, Deferred }

    internal static FacetReductionRefusal Reduce(FacetShellData source, Vector3d[]? normals, int target,
        CancellationToken cancellationToken, out FacetReductionResult? result)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (target < 0)
            return FacetReductionRefusal.NegativeTarget;
        var refused = FacetMeshReductionInput.Prepare(source, normals, cancellationToken, out var topology);
        if (topology is null)
            return refused;

        var origin = source.Points.Length > 0 ? source.Points[0] : default;
        var faces = new (uint A, uint B, uint C)?[topology.TriangleCount];
        var quadrics = new FacetReductionQuadric[source.Points.Length];
        var incidence = Enumerable.Range(0, source.Points.Length).Select(_ => new List<int>()).ToArray();
        var attributes = normals is null ? null : new Vector3d[checked(topology.TriangleCount * 3)];
        var fileOrder = 0;
        for (var i = 0; i < source.Triangles.Length; i++)
        {
            CheckStride(i, cancellationToken);
            if (!topology.RetainedFaces[i])
                continue;
            var (a, b, c) = source.Triangles[i];
            var (u, v, w) = (source.Points[a], source.Points[b], source.Points[c]);
            if (!FacetReductionContact.HasCertainArea(new((a, b, c), u.OffsetFrom(default), v.OffsetFrom(default), w.OffsetFrom(default))))
                return FacetReductionRefusal.UncertainTriangle;
            if (!FacetReductionQuadric.TryCreate(u.OffsetFrom(origin), v.OffsetFrom(origin), w.OffsetFrom(origin), out var quadric) ||
                !AddCorner(a) || !AddCorner(b) || !AddCorner(c))
                return FacetReductionRefusal.QuadricOverflow;
            if (normals is not null)
                normals.AsSpan(3 * i, 3).CopyTo(attributes.AsSpan(3 * fileOrder, 3));
            faces[fileOrder++] = (a, b, c);

            bool AddCorner(uint vertex)
            {
                if (!quadrics[vertex].TryMerge(quadric, out var sum))
                    return false;
                quadrics[vertex] = sum;
                incidence[vertex].Add(fileOrder);
                return true;
            }
        }
        var working = new FacetReductionWorkingMesh(source.Points, faces, attributes, incidence, cancellationToken);
        Collapse(working, quadrics, origin, topology.ProtectedVertices, topology.TriangleCount, target, cancellationToken);
        var compact = Compact(working, source.Triangles.Length, source.Triangles.Length - topology.TriangleCount,
            topology.IsClosed, cancellationToken);
        if (!NormalizeDuplicateWinding(compact, cancellationToken))
            return FacetReductionRefusal.UncertainVolume;
        result = compact;
        return FacetReductionRefusal.None;
    }

    private static void Collapse(FacetReductionWorkingMesh mesh, FacetReductionQuadric[] quadrics, Point3d origin, bool[] protectedVertices,
        int remaining, int target, CancellationToken cancellationToken)
    {
        var queue = new PriorityQueue<uint, (ushort Band, long Ticket)>();
        var state = new QueueState[mesh.Points.Length];
        var ticket = 0L;
        Span<(uint From, uint To)> star = stackalloc (uint, uint)[FacetReductionStar.MaximumSize];
        var scored = new List<(ulong Cost, ulong Distance, uint Vertex)>(FacetReductionStar.MaximumSize);
        for (var vertex = 0; vertex < mesh.Points.Length; vertex++)
        {
            CheckStride(vertex, cancellationToken);
            if (protectedVertices[vertex] ||
                !FacetReductionStar.TryRead((uint)vertex, mesh.Faces, mesh.IncidentFaces[vertex], requireInterior: true, star, out _))
                continue;
            CollectCosts((uint)vertex, star[..mesh.IncidentFaces[vertex].Count]);
            if (scored.Count > 0)
                Queue((uint)vertex, Band(scored.Min().Cost));
        }

        var proposed = new List<FacetReductionWorkingMesh.Replacement>(FacetReductionStar.MaximumSize);
        var attempts = 0;
        while (remaining - target >= 2 && queue.TryDequeue(out var from, out var priority))
        {
            if ((attempts++ & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var previous = state[from];
            state[from] = QueueState.Idle;
            if (priority.Band == 0 && previous == QueueState.Deferred)
            {
                Queue(from, 0);
                continue;
            }
            if (!FacetReductionStar.TryRead(from, mesh.Faces, mesh.IncidentFaces[from], requireInterior: true, star, out _))
                continue;
            var links = star[..mesh.IncidentFaces[from].Count];
            CollectCosts(from, links);
            scored.Sort();
            foreach (var (cost, _, to) in scored)
            {
                var next = Band(cost);
                if (next > priority.Band)
                {
                    Queue(from, next);
                    break;
                }
                if (!quadrics[from].TryMerge(quadrics[to], out var merged) ||
                    !mesh.TryCollapse(from, to, links, proposed, cancellationToken, out var retainedNormal))
                    continue;
                quadrics[to] = merged;
                var affected = mesh.IncidentFaces[from];
                mesh.IncidentFaces[from] = [];
                var replacement = 0;
                foreach (var id in affected)
                {
                    var face = mesh.Faces[id]!.Value;
                    Apply(face.A, id);
                    Apply(face.B, id);
                    Apply(face.C, id);
                    if (FacetReductionStar.Contains(face, to))
                    {
                        mesh.Faces[id] = null;
                        mesh.RemoveFace(id);
                        remaining--;
                    }
                    else
                        mesh.ReplaceFace(proposed[replacement++], to, retainedNormal);
                }
                break;
            }

            void Apply(uint vertex, int id)
            {
                if (vertex == from)
                    return;
                var ids = mesh.IncidentFaces[vertex];
                var slot = ids.IndexOf(id);
                ids[slot] = ids[^1];
                ids.RemoveAt(ids.Count - 1);
                if (protectedVertices[vertex])
                    return;
                if (priority.Band == 0 && state[vertex] == QueueState.Ready)
                    state[vertex] = QueueState.Deferred;
                Queue(vertex, priority.Band);
            }
        }

        void CollectCosts(uint vertex, ReadOnlySpan<(uint From, uint To)> links)
        {
            scored.Clear();
            foreach (var (to, _) in links)
            {
                if (!quadrics[vertex].TryEvaluatePair(quadrics[to], mesh.Points[to].OffsetFrom(origin), out var cost))
                    continue;
                var displacement = mesh.Points[to].OffsetFrom(mesh.Points[vertex]);
                scored.Add((BitConverter.DoubleToUInt64Bits(cost), BitConverter.DoubleToUInt64Bits(displacement.LengthSquared), to));
            }
        }

        void Queue(uint vertex, ushort priority)
        {
            if (state[vertex] != QueueState.Idle)
                return;
            state[vertex] = QueueState.Ready;
            queue.Enqueue(vertex, (priority, ticket++));
        }

        static ushort Band(ulong cost) => (ushort)(cost >> 50);
    }

    private static FacetReductionResult Compact(FacetReductionWorkingMesh mesh, int original, int duplicates, bool closed,
        CancellationToken cancellationToken)
    {
        var vertices = new List<Point3d>();
        var index = new uint[mesh.Points.Length];
        for (var i = 0; i < index.Length; i++)
        {
            CheckStride(i, cancellationToken);
            if (mesh.IncidentFaces[i].Count == 0)
                continue;
            index[i] = (uint)vertices.Count;
            vertices.Add(mesh.Points[i]);
        }
        var triangles = new List<(uint A, uint B, uint C)>();
        List<Vector3d>? normals = mesh.Normals is null ? null : [];
        for (var i = 0; i < mesh.Faces.Length; i++)
        {
            CheckStride(i, cancellationToken);
            if (mesh.Faces[i] is not { } face)
                continue;
            triangles.Add((index[face.A], index[face.B], index[face.C]));
            if (normals is not null && mesh.Normals is { } attributes)
            {
                normals.Add(attributes[i * 3]);
                normals.Add(attributes[i * 3 + 1]);
                normals.Add(attributes[i * 3 + 2]);
            }
        }
        cancellationToken.ThrowIfCancellationRequested();
        return new(new([.. vertices], [.. triangles]), normals?.ToArray(), original, duplicates, closed);
    }

    private static bool NormalizeDuplicateWinding(FacetReductionResult result, CancellationToken cancellationToken)
    {
        if (result.RemovedDuplicateTriangles == 0 || !result.IsClosed)
            return true;
        var origin = new RoundedVector3d(result.Mesh.Points[0]);
        var volume = default(RoundedInterval);
        for (var i = 0; i < result.Mesh.Triangles.Length; i++)
        {
            CheckStride(i, cancellationToken);
            var (a, b, c) = result.Mesh.Triangles[i];
            var u = new RoundedVector3d(result.Mesh.Points[a]) - origin;
            var v = new RoundedVector3d(result.Mesh.Points[b]) - origin;
            var w = new RoundedVector3d(result.Mesh.Points[c]) - origin;
            volume += u.Dot(v.Cross(w));
        }
        if (!double.IsFinite(volume.Low) || !double.IsFinite(volume.High) || volume.Low <= 0 && volume.High >= 0)
            return false;
        if (volume.High < 0)
        {
            for (var i = 0; i < result.Mesh.Triangles.Length; i++)
            {
                CheckStride(i, cancellationToken);
                ref var triangle = ref result.Mesh.Triangles[i];
                (triangle.B, triangle.C) = (triangle.C, triangle.B);
                if (result.Normals is { } normals)
                    (normals[3 * i + 1], normals[3 * i + 2]) = (normals[3 * i + 2], normals[3 * i + 1]);
            }
        }
        return true;
    }

    private static void CheckStride(int index, CancellationToken cancellationToken)
    {
        if ((index & 4095) == 0)
            cancellationToken.ThrowIfCancellationRequested();
    }
}
