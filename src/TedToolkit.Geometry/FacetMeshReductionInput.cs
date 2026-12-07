// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's retained face slots and protected edges in mesh_reduce/topology.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal enum FacetReductionRefusal
{
    None,
    NonfinitePosition,
    InvalidCornerNormals,
    InvalidTriangle,
    OppositeDuplicate,
    DuplicateCornerNormals,
    NonManifold,
    NegativeTarget,
    UncertainTriangle,
    QuadricOverflow,
    UncertainVolume,
}

internal sealed record FacetReductionTopology(bool[] ProtectedVertices, bool[] RetainedFaces, int TriangleCount, bool IsClosed);

internal static class FacetMeshReductionInput
{
    private const double CreaseCosine = 0.8660254037844386;
    private const double NormalComponentTolerance = 7.105427357601002e-15;

    internal static FacetReductionRefusal Prepare(FacetShellData mesh, Vector3d[]? cornerNormals, CancellationToken cancellationToken,
        out FacetReductionTopology? topology)
    {
        topology = null;
        cancellationToken.ThrowIfCancellationRequested();
        for (var i = 0; i < mesh.Points.Length; i++)
        {
            CheckStride(i, cancellationToken);
            if (!mesh.Points[i].IsFinite)
                return FacetReductionRefusal.NonfinitePosition;
        }
        if (cornerNormals is not null)
        {
            if (cornerNormals.LongLength != mesh.Triangles.LongLength * 3)
                return FacetReductionRefusal.InvalidCornerNormals;
            for (var i = 0; i < cornerNormals.Length; i++)
            {
                CheckStride(i, cancellationToken);
                if (!cornerNormals[i].IsFinite)
                    return FacetReductionRefusal.InvalidCornerNormals;
            }
        }
        var retained = new bool[mesh.Triangles.Length];
        var count = MarkDuplicates(mesh, cornerNormals, retained, cancellationToken, out var refusal);
        if (refusal != FacetReductionRefusal.None)
            return refusal;
        var edges = new (ulong Edge, uint Use)[checked(3 * count)];
        var cursor = 0;
        for (var i = 0; i < retained.Length; i++)
        {
            CheckStride(i, cancellationToken);
            if (!retained[i])
                continue;
            var (a, b, c) = mesh.Triangles[i];
            AddEdge(a, b, (uint)i);
            AddEdge(b, c, (uint)i);
            AddEdge(c, a, (uint)i);
        }
        SortRecords(edges, cancellationToken);
        var protectedVertices = new bool[mesh.Points.Length];
        var closed = count > 0;
        for (var at = 0; at < edges.Length;)
        {
            CheckStride(at, cancellationToken);
            var (key, first) = edges[at];
            var next = at + 1;
            while (next < edges.Length && edges[next].Edge == key)
                next++;
            var low = (uint)(key >> 32);
            var high = (uint)key;
            if (next - at == 1)
            {
                closed = false;
                protectedVertices[low] = true;
                protectedVertices[high] = true;
            }
            else
            {
                var second = edges[at + 1].Use;
                if (next - at != 2 || (first & 1) == (second & 1))
                    return FacetReductionRefusal.NonManifold;
                if ((!protectedVertices[low] || !protectedVertices[high]) &&
                    IsProtectedEdge(mesh, cornerNormals, low, high, (int)(first >> 1), (int)(second >> 1)))
                {
                    protectedVertices[low] = true;
                    protectedVertices[high] = true;
                }
            }
            at = next;
        }
        cancellationToken.ThrowIfCancellationRequested();
        topology = new(protectedVertices, retained, count, closed);
        return FacetReductionRefusal.None;

        void AddEdge(uint from, uint to, uint face)
        {
            var key = ((ulong)Math.Min(from, to) << 32) | Math.Max(from, to);
            edges[cursor++] = (key, (face << 1) | (from < to ? 1u : 0u));
        }
    }

    private static int MarkDuplicates(FacetShellData mesh, Vector3d[]? normals, bool[] retained,
        CancellationToken cancellationToken, out FacetReductionRefusal refusal)
    {
        var faces = new (uint Low, uint Mid, uint High, int Face)[mesh.Triangles.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            CheckStride(i, cancellationToken);
            var (a, b, c) = mesh.Triangles[i];
            if (a == b || a == c || b == c || a >= mesh.Points.Length || b >= mesh.Points.Length || c >= mesh.Points.Length)
            {
                refusal = FacetReductionRefusal.InvalidTriangle;
                return 0;
            }
            var low = Math.Min(a, Math.Min(b, c));
            var high = Math.Max(a, Math.Max(b, c));
            faces[i] = (low, a ^ b ^ c ^ low ^ high, high, i);
        }
        SortRecords(faces, cancellationToken);
        var original = -1;
        var key = (0u, 0u, 0u);
        var count = 0;
        refusal = FacetReductionRefusal.None;
        for (var i = 0; i < faces.Length; i++)
        {
            CheckStride(i, cancellationToken);
            var (low, mid, high, face) = faces[i];
            if (original >= 0 && key == (low, mid, high))
            {
                refusal = ValidateDuplicate(mesh.Triangles, normals, original, face);
                if (refusal != FacetReductionRefusal.None)
                    return 0;
                continue;
            }
            retained[face] = true;
            original = face;
            key = (low, mid, high);
            count++;
        }
        return count;
    }

    private static FacetReductionRefusal ValidateDuplicate((uint A, uint B, uint C)[] triangles, Vector3d[]? normals,
        int first, int duplicate)
    {
        var original = triangles[first];
        var repeat = triangles[duplicate];
        var start = CornerAt(original, repeat.A);
        var reordered = start switch
        {
            1 => (original.B, original.C, original.A),
            2 => (original.C, original.A, original.B),
            _ => original,
        };
        if (reordered != repeat)
            return FacetReductionRefusal.OppositeDuplicate;
        if (normals is not null)
        {
            for (var i = 0; i < 3; i++)
                if (normals[3 * first + (start + i) % 3] != normals[3 * duplicate + i])
                    return FacetReductionRefusal.DuplicateCornerNormals;
        }
        return FacetReductionRefusal.None;
    }

    private static bool IsProtectedEdge(FacetShellData mesh, Vector3d[]? normals, uint low, uint high, int first, int second)
    {
        var a = mesh.Triangles[first];
        var b = mesh.Triangles[second];
        if (normals is not null &&
            (!SameNormalDirection(normals[3 * first + CornerAt(a, low)], normals[3 * second + CornerAt(b, low)]) ||
             !SameNormalDirection(normals[3 * first + CornerAt(a, high)], normals[3 * second + CornerAt(b, high)])))
            return true;
        return !TryFaceNormal(mesh.Points[a.A], mesh.Points[a.B], mesh.Points[a.C], out var left) ||
            !TryFaceNormal(mesh.Points[b.A], mesh.Points[b.B], mesh.Points[b.C], out var right) ||
            left.Dot(right) <= CreaseCosine;
    }

    internal static bool TryFaceNormal(Point3d a, Point3d b, Point3d c, out Vector3d unit)
    {
        unit = default;
        var u = b.OffsetFrom(a);
        var v = c.OffsetFrom(a);
        var scale = Math.Max(u.MaximumMagnitude, v.MaximumMagnitude);
        if (!(scale > 0 && double.IsFinite(scale)))
            return false;
        var cross = u.Divide(scale).Cross(v.Divide(scale));
        var length = Math.Sqrt(cross.LengthSquared);
        if (!(length > 1e-14 && double.IsFinite(length)))
            return false;
        unit = cross.Divide(length);
        return true;
    }

    internal static bool SameNormalDirection(Vector3d a, Vector3d b)
    {
        if (a == b)
            return a != default;
        var sa = a.MaximumMagnitude;
        var sb = b.MaximumMagnitude;
        return sa > 0 && sb > 0 && a.Divide(sa).Subtract(b.Divide(sb)).MaximumMagnitude <= NormalComponentTolerance;
    }

    private static int CornerAt((uint A, uint B, uint C) triangle, uint vertex) =>
        triangle.A == vertex ? 0 : triangle.B == vertex ? 1 : 2;

    private static void CheckStride(int work, CancellationToken cancellationToken)
    {
        if ((work & 4095) == 0)
            cancellationToken.ThrowIfCancellationRequested();
    }

    private static void SortRecords<T>(T[] records, CancellationToken cancellationToken) where T : struct, IComparable<T>
    {
        var work = 0;
        cancellationToken.ThrowIfCancellationRequested();
        for (var i = records.Length / 2 - 1; i >= 0; i--)
            Sift(i, records.Length);
        for (var end = records.Length - 1; end > 0; end--)
        {
            (records[0], records[end]) = (records[end], records[0]);
            Sift(0, end);
        }
        cancellationToken.ThrowIfCancellationRequested();

        void Sift(int root, int length)
        {
            while (root < length / 2)
            {
                CheckStride(work++, cancellationToken);
                var left = 2 * root + 1;
                var right = left + 1;
                var child = right < length && records[left].CompareTo(records[right]) < 0 ? right : left;
                if (records[root].CompareTo(records[child]) >= 0)
                    return;
                (records[root], records[child]) = (records[child], records[root]);
                root = child;
            }
        }
    }
}
