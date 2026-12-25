// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) The Rust Project Contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/ray.rs::Scene and choose.

using System.Diagnostics.CodeAnalysis;
using System.Numerics;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

internal sealed class BrepRaySceneArbitration<TOwner> where TOwner : struct
{
    internal const int MaximumFaces = 8192;
    internal const int MaximumContextRecords = 64;
    // In Rust 1.99.1, ray.rs::Candidate is Freeze and occupies 32 bytes on x64.
    // Its general small sort preserves equal depths through 32 entries (48 * 32 <= 4096).
    private const int InsertionSortSize = 32;

    private enum TargetKind { Owned, Foreign, Context }

    private readonly record struct Target(TargetKind Kind, TOwner Owner = default);
    private sealed record CachedPreparation(IBrepPreparedRaySceneFace? Face, ulong Cost);

    private struct FaceEntry(int record, BrepFaceId face, Target target, BrepRaySceneBounds? bounds)
    {
        internal readonly int Record = record;
        internal readonly BrepFaceId Face = face;
        internal readonly Target Target = target;
        internal readonly BrepRaySceneBounds? Bounds = bounds;
        internal CachedPreparation? Cache;
    }

    private struct Candidate(int face, BrepRaySceneInterval depth)
    {
        internal readonly int Face = face;
        internal BrepRaySceneInterval Depth = depth;
        internal bool Possible = true;
        internal readonly long DepthKey => TotalKey(Depth.Lower);
    }

    private readonly BrepRecord[] _records;
    private readonly FaceEntry[] _faces;
    private readonly IBrepRaySceneFaceSource _source;

    private BrepRaySceneArbitration(BrepRecord[] records, FaceEntry[] faces, IBrepRaySceneFaceSource source) =>
        (_records, _faces, _source) = (records, faces, source);

    internal static bool TryPrepare(BrepRecord edited, ReadOnlySpan<TOwner?> owners, ReadOnlySpan<BrepRecord> context,
        IBrepRaySceneFaceSource source, ref ulong work, [NotNullWhen(true)] out BrepRaySceneArbitration<TOwner>? scene,
        out BrepRaySceneError error)
    {
        ArgumentNullException.ThrowIfNull(edited);
        ArgumentNullException.ThrowIfNull(source);
        scene = null;
        var editedCount = FaceCount(edited);
        if (editedCount != owners.Length)
        {
            error = BrepRaySceneError.InvalidOwnerMap;
            return false;
        }
        if (context.Length > MaximumContextRecords)
        {
            error = BrepRaySceneError.GeometryBudget;
            return false;
        }

        long count = editedCount;
        foreach (var record in context)
        {
            ArgumentNullException.ThrowIfNull(record);
            count += FaceCount(record);
        }
        if (count > MaximumFaces)
        {
            error = BrepRaySceneError.GeometryBudget;
            return false;
        }
        if (!BrepRaySceneWork.TrySpend(ref work, (ulong)count))
        {
            error = BrepRaySceneError.ProofWorkExhausted;
            return false;
        }

        try
        {
            var faces = new FaceEntry[(int)count];
            var written = 0;
            for (var index = 0; index < editedCount; index++)
            {
                var target = owners[index] is { } owner ? new Target(TargetKind.Owned, owner) : new(TargetKind.Foreign);
                if (!TryReadFace(source, edited, 0, new(index), target, ref work, out faces[written++], out error))
                    return false;
            }
            for (var recordIndex = 0; recordIndex < context.Length; recordIndex++)
            {
                var record = context[recordIndex];
                var recordCount = FaceCount(record);
                for (var index = 0; index < recordCount; index++)
                    if (!TryReadFace(source, record, recordIndex + 1, new(index), new(TargetKind.Context), ref work,
                            out faces[written++], out error))
                        return false;
            }

            var records = new BrepRecord[1 + context.Length];
            records[0] = edited;
            context.CopyTo(records.AsSpan(1));
            scene = new(records, faces, source);
            error = BrepRaySceneError.None;
            return true;
        }
        catch (OutOfMemoryException)
        {
            error = BrepRaySceneError.ProofAllocation;
            return false;
        }
    }

    internal bool TryFront(Point3d origin, Vector3d direction, double depthStart, double depthEnd, ref ulong work,
        out BrepRaySceneResult<TOwner> result, out BrepRaySceneError error)
    {
        result = default;
        if (!origin.IsFinite || !direction.IsFinite || direction.X == 0 && direction.Y == 0 && direction.Z == 0 ||
            !double.IsFinite(depthStart) || !double.IsFinite(depthEnd) || depthStart < 0 || depthStart >= depthEnd)
        {
            error = BrepRaySceneError.InvalidRay;
            return false;
        }

        var depth = new BrepRaySceneInterval(depthStart, depthEnd);
        error = BrepRaySceneError.ProofWorkExhausted;
        try
        {
            var candidates = new Candidate[_faces.Length];
            var count = 0;
            for (var index = 0; index < _faces.Length; index++)
            {
                if (!BrepRaySceneWork.TrySpend(ref work, 8))
                    return false;

                var band = depth;
                if (_faces[index].Bounds is { } bounds && !bounds.TryIntersect(origin, direction, depth, out band))
                    continue;
                candidates[count++] = new(index, band);
            }

            var sortCost = count == 0 ? 0UL : (ulong)count * (ulong)(BitOperations.Log2((uint)count) + 2);
            if (!BrepRaySceneWork.TrySpend(ref work, sortCost))
                return false;
            SortCandidates(candidates.AsSpan(0, count));

            Target? best = null;
            var upper = double.PositiveInfinity;
            for (var index = 0; index < count; index++)
            {
                if (!BrepRaySceneWork.TrySpend(ref work, 1))
                    return false;

                ref var candidate = ref candidates[index];
                if (best.HasValue && upper < candidate.Depth.Lower)
                    break;
                if (!TryGetPrepared(ref _faces[candidate.Face], ref work, out var prepared, out var preparationError))
                {
                    error = preparationError;
                    return false;
                }
                if (prepared is null)
                    continue;

                var status = prepared.Prove(origin, direction, depth, ref work, out var proof);
                if (ReadFatalError(status) is { } proofError)
                {
                    error = proofError;
                    return false;
                }
                if (status == BrepRayFaceStatus.Refused)
                    continue;

                var witness = candidate.Depth;
                switch (proof.Outcome)
                {
                    case BrepRayFaceOutcome.Miss:
                        candidate.Possible = false;
                        continue;
                    case BrepRayFaceOutcome.Unique:
                        if (!proof.Depth.IsFiniteOrdered || !candidate.Depth.TryIntersect(proof.Depth, out witness))
                            continue;
                        break;
                    case BrepRayFaceOutcome.Multiple:
                        break;
                    default:
                        continue;
                }

                candidate.Depth = witness;
                if (!best.HasValue || witness.Upper < upper)
                {
                    best = _faces[candidate.Face].Target;
                    upper = witness.Upper;
                }
            }

            if (!BrepRaySceneWork.TrySpend(ref work, (ulong)count))
                return false;

            result = Arbitrate(candidates.AsSpan(0, count), best, upper);
            error = BrepRaySceneError.None;
            return true;
        }
        catch (OutOfMemoryException)
        {
            error = BrepRaySceneError.ProofAllocation;
            return false;
        }
    }

    private BrepRaySceneResult<TOwner> Arbitrate(ReadOnlySpan<Candidate> candidates, Target? best, double upper)
    {
        var lower = upper;
        foreach (ref readonly var candidate in candidates)
        {
            if (!candidate.Possible)
                continue;
            if (best is not { } target)
                return new(BrepRaySceneOutcome.Unresolved);

            if (_faces[candidate.Face].Target == target)
                lower = Math.Min(lower, candidate.Depth.Lower);
            else if (candidate.Depth.Lower <= upper)
                return new(BrepRaySceneOutcome.Unresolved);
        }

        var depth = new BrepRaySceneInterval(lower, upper);
        return best switch
        {
            { Kind: TargetKind.Owned } target => new(BrepRaySceneOutcome.Hit, target.Owner, depth),
            { Kind: TargetKind.Foreign } => new(BrepRaySceneOutcome.Foreign, Depth: depth),
            { Kind: TargetKind.Context } => new(BrepRaySceneOutcome.Occluded, Depth: depth),
            _ => new(BrepRaySceneOutcome.Miss),
        };
    }

    private bool TryGetPrepared(ref FaceEntry entry, ref ulong work, out IBrepPreparedRaySceneFace? prepared,
        out BrepRaySceneError error)
    {
        var cached = Volatile.Read(ref entry.Cache);
        if (cached is not null && BrepRaySceneWork.TrySpend(ref work, cached.Cost))
        {
            prepared = cached.Face;
            error = BrepRaySceneError.None;
            return true;
        }

        var before = work;
        var status = _source.Prepare(_records[entry.Record], entry.Face, ref work, out var freshFace);
        if (ReadFatalError(status) is { } fatal)
        {
            prepared = null;
            error = fatal;
            return false;
        }

        var cost = before >= work ? before - work : 0;
        var fresh = new CachedPreparation(status == BrepRayFaceStatus.Qualified ? freshFace : null, cost);
        prepared = (Interlocked.CompareExchange(ref entry.Cache, fresh, null) ?? fresh).Face;
        error = BrepRaySceneError.None;
        return true;
    }

    private static bool TryReadFace(IBrepRaySceneFaceSource source, BrepRecord record, int recordIndex, BrepFaceId face,
        Target target, ref ulong work, out FaceEntry entry, out BrepRaySceneError error)
    {
        var status = source.ReadBounds(record, face, ref work, out var bounds);
        if (ReadFatalError(status) is { } fatal)
        {
            entry = default;
            error = fatal;
            return false;
        }

        entry = new(recordIndex, face, target, status == BrepRayFaceStatus.Qualified && bounds.IsFiniteOrdered ? bounds : null);
        error = BrepRaySceneError.None;
        return true;
    }

    private static int FaceCount(BrepRecord record) => record.Faces.IsDefault ? 0 : record.Faces.Length;

    private static BrepRaySceneError? ReadFatalError(BrepRayFaceStatus status) => status switch
    {
        BrepRayFaceStatus.WorkExhausted => BrepRaySceneError.ProofWorkExhausted,
        BrepRayFaceStatus.Allocation => BrepRaySceneError.ProofAllocation,
        BrepRayFaceStatus.InvalidRay => BrepRaySceneError.ProofInvalidRay,
        _ => null,
    };

    // A short budget can reveal which tied face was prepared first. Match the x64 Candidate
    // permutation of Rust 1.99.1 library/core/src/slice/sort/unstable/mod.rs::ipnsort.
    private static void SortCandidates(Span<Candidate> candidates)
    {
        if (candidates.Length > InsertionSortSize)
        {
            var descending = candidates[1].DepthKey < candidates[0].DepthKey;
            var run = 2;
            while (run < candidates.Length && (candidates[run].DepthKey < candidates[run - 1].DepthKey) == descending)
                run++;
            if (run == candidates.Length)
            {
                if (descending)
                    candidates.Reverse();
                return;
            }
        }
        QuickSort(candidates, null, 2 * BitOperations.Log2((uint)candidates.Length));
    }

    // unstable/quicksort.rs::quicksort. The face limit bounds the recursion to 26 partitions.
    private static void QuickSort(Span<Candidate> candidates, long? predecessor, int limit)
    {
        while (candidates.Length > InsertionSortSize)
        {
            if (limit == 0)
            {
                HeapSort(candidates);
                return;
            }
            limit--;
            var pivot = ChoosePivot(candidates);
            var key = candidates[pivot].DepthKey;
            // The predecessor is a lower bound. A repeated pivot groups all equal entries
            // on its left and leaves only strictly greater depths for the next partition.
            var repeated = predecessor.HasValue && predecessor.Value >= key;
            var split = Partition(candidates, pivot, repeated);
            if (!repeated)
                QuickSort(candidates[..split], predecessor, limit);
            predecessor = repeated ? null : key;
            candidates = candidates[(split + 1)..];
        }

        // shared/smallsort.rs preserves the relative order of ties in these leaves.
        for (var index = 1; index < candidates.Length; index++)
        {
            var item = candidates[index];
            var slot = index;
            while (slot > 0 && item.DepthKey < candidates[slot - 1].DepthKey)
            {
                candidates[slot] = candidates[slot - 1];
                slot--;
            }
            candidates[slot] = item;
        }
    }

    // shared/pivot.rs::{choose_pivot, median3_rec, median3}. Three equal samples select b.
    private static int ChoosePivot(ReadOnlySpan<Candidate> candidates)
    {
        var stride = candidates.Length / 8;
        var a = 0;
        var b = 4 * stride;
        var c = 7 * stride;
        if (candidates.Length >= 64)
        {
            a += ChoosePivot(candidates.Slice(a, stride));
            b += ChoosePivot(candidates.Slice(b, stride));
            c += ChoosePivot(candidates.Slice(c, stride));
        }
        var ab = candidates[a].DepthKey < candidates[b].DepthKey;
        if (ab != (candidates[a].DepthKey < candidates[c].DepthKey))
            return a;
        return (candidates[b].DepthKey < candidates[c].DepthKey) ^ ab ? c : b;
    }

    // unstable/quicksort.rs::partition_lomuto_branchless_cyclic visits the first
    // non-pivot element last. Ordinary pairwise swaps would permute equal depths differently.
    private static int Partition(Span<Candidate> candidates, int pivot, bool includeEqual)
    {
        (candidates[0], candidates[pivot]) = (candidates[pivot], candidates[0]);
        var key = candidates[0].DepthKey;
        var saved = candidates[1];
        var left = 1;
        for (var right = 2; right <= candidates.Length; right++)
        {
            var item = right == candidates.Length ? saved : candidates[right];
            candidates[right - 1] = candidates[left];
            candidates[left] = item;
            if (includeEqual ? item.DepthKey <= key : item.DepthKey < key)
                left++;
        }
        var split = left - 1;
        (candidates[0], candidates[split]) = (candidates[split], candidates[0]);
        return split;
    }

    // unstable/heapsort.rs chooses the left child on equal depths.
    private static void HeapSort(Span<Candidate> candidates)
    {
        for (var root = candidates.Length / 2 - 1; root >= 0; root--)
            SiftDown(candidates, root);
        for (var end = candidates.Length - 1; end > 0; end--)
        {
            (candidates[0], candidates[end]) = (candidates[end], candidates[0]);
            SiftDown(candidates[..end], 0);
        }

        static void SiftDown(Span<Candidate> heap, int node)
        {
            while (2 * node + 1 < heap.Length)
            {
                var child = 2 * node + 1;
                if (child + 1 < heap.Length && heap[child].DepthKey < heap[child + 1].DepthKey)
                    child++;
                if (heap[node].DepthKey >= heap[child].DepthKey)
                    break;
                (heap[node], heap[child]) = (heap[child], heap[node]);
                node = child;
            }
        }
    }

    private static long TotalKey(double value)
    {
        var bits = BitConverter.DoubleToInt64Bits(value);
        return bits ^ ((bits >> 63) & long.MaxValue);
    }
}
